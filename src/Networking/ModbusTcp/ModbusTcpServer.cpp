/*
 * ModbusTcpServer.cpp
 *
 * See ModbusTcpServer.h and MODBUS_TCP.md.
 */

#include "ModbusTcpServer.h"

#if SUPPORT_MODBUS_TCP

#include <GCodes/GCodeBuffer/GCodeBuffer.h>
#include <GCodes/GCodeException.h>
#include <ObjectModel/Variable.h>
#include <Platform/RepRap.h>
#include <Version.h>

// Flash on the MB6HC is nearly full, and none of this code is speed-critical (it handles a few requests per PLC scan), so optimise it for size.
// This only affects functions defined below; the RRF headers included above keep the project-wide -O2.
#if defined(__GNUC__) && !defined(__clang__)
# pragma GCC optimize ("Os")
#endif

using ModbusCore::Table;

static ModbusTcpServer theServer;

// Identification returned by Modbus function 43/14
static const ModbusCore::DeviceIdentity deviceIdentity = { "Duet3D", FIRMWARE_NAME, VERSION };

/*static*/ ModbusTcpServer& ModbusTcpServer::Instance() noexcept
{
	return theServer;
}

// The heartbeat defaults match the PLC this server stands in for: holding register 40004 (address 3) counts 0 to 9999, one step every 500ms
ModbusTcpServer::ModbusTcpServer() noexcept
	: unitIdFilter(-1),
	  heartbeatRegister(DefaultHeartbeatRegister), heartbeatInterval(DefaultHeartbeatInterval), lastHeartbeatTime(0), heartbeatMax(DefaultHeartbeatMax),
	  stringsByteSwapped(true),
	  numRequests(0), numExceptions(0), numRejected(0), numTakenOver(0), lastRequestTime(0), numClients(0), hadRequest(false)
{
}

// Object model table and functions
// Note: if using GCC version 7.3.1 20180622 and lambda functions are used in this table, you must compile this file with option -std=gnu++17.
// Otherwise the table will be allocated in RAM instead of flash, which wastes too much RAM.

// Macro to build a standard lambda function that includes the necessary type conversions
#define OBJECT_MODEL_FUNC(...)					OBJECT_MODEL_FUNC_BODY(ModbusTcpServer, __VA_ARGS__)
#define OBJECT_MODEL_ARRAY_VALUE(...)			OBJECT_MODEL_ARRAY_VALUE_BODY(ModbusTcpServer, __VA_ARGS__)

// The tables are read without taking the mutex. Each value is a single byte or an aligned 16-bit word, so a read never sees half of a write.
constexpr ObjectModelArrayTableEntry ModbusTcpServer::objectModelArrayTable[] =
{
	// 0. Coils
	{
		nullptr,
		OBJECT_MODEL_ARRAY_COUNT_NOSELF(ModbusCore::NumCoils),
		OBJECT_MODEL_ARRAY_VALUE(self->store.GetBit(Table::coils, context.GetLastIndex()))
	},
	// 1. Discrete inputs
	{
		nullptr,
		OBJECT_MODEL_ARRAY_COUNT_NOSELF(ModbusCore::NumDiscreteInputs),
		OBJECT_MODEL_ARRAY_VALUE(self->store.GetBit(Table::discreteInputs, context.GetLastIndex()))
	},
	// 2. Input registers
	{
		nullptr,
		OBJECT_MODEL_ARRAY_COUNT_NOSELF(ModbusCore::NumInputRegisters),
		OBJECT_MODEL_ARRAY_VALUE((int32_t)self->store.Get(Table::inputRegisters, context.GetLastIndex()))
	},
	// 3. Holding registers
	{
		nullptr,
		OBJECT_MODEL_ARRAY_COUNT_NOSELF(ModbusCore::NumHoldingRegisters),
		OBJECT_MODEL_ARRAY_VALUE((int32_t)self->store.Get(Table::holdingRegisters, context.GetLastIndex()))
	},
};

DEFINE_GET_OBJECT_MODEL_ARRAY_TABLE(ModbusTcpServer)

constexpr ObjectModelTableEntry ModbusTcpServer::objectModelTable[] =
{
	// These entries must be in alphabetical order
	{ "clients",			OBJECT_MODEL_FUNC((int32_t)self->numClients),					ObjectModelEntryFlags::none },
	{ "coils",				OBJECT_MODEL_FUNC_ARRAY(0),										ObjectModelEntryFlags::none },
	{ "discreteInputs",		OBJECT_MODEL_FUNC_ARRAY(1),										ObjectModelEntryFlags::none },
	{ "exceptions",			OBJECT_MODEL_FUNC((int32_t)self->numExceptions),				ObjectModelEntryFlags::none },
	{ "holdingRegisters",	OBJECT_MODEL_FUNC_ARRAY(3),										ObjectModelEntryFlags::none },
	{ "idleTime",			OBJECT_MODEL_FUNC(self->GetIdleTime(), 1),						ObjectModelEntryFlags::none },
	{ "inputRegisters",		OBJECT_MODEL_FUNC_ARRAY(2),										ObjectModelEntryFlags::none },
	{ "requests",			OBJECT_MODEL_FUNC((int32_t)self->numRequests),					ObjectModelEntryFlags::none },
	{ "seq",				OBJECT_MODEL_FUNC((int32_t)self->store.GetChangeCount()),		ObjectModelEntryFlags::none },
};

constexpr uint8_t ModbusTcpServer::objectModelTableDescriptor[] = { 1, 9 };

DEFINE_GET_OBJECT_MODEL_TABLE(ModbusTcpServer)

size_t ModbusTcpServer::GetMaxElementsToReturn(const ObjectModelArrayTableEntry *entry, const ObjectExplorationContext& context) const noexcept
{
	// All our arrays are register tables
	return MaxReportedElementsWhenNested;
}

void ModbusTcpServer::Init() noexcept
{
	mutex.Create("Modbus");
}

// Called from the Network task loop
void ModbusTcpServer::Spin() noexcept
{
	const int reg = heartbeatRegister;
	if (reg >= 0)
	{
		const uint32_t now = millis();
		if (now - lastHeartbeatTime >= heartbeatInterval)
		{
			lastHeartbeatTime = now;
			MutexLocker lock(mutex);
			const uint16_t val = store.Get(Table::holdingRegisters, (size_t)reg);
			store.Set(Table::holdingRegisters, (size_t)reg, (val >= heartbeatMax) ? 0 : (uint16_t)(val + 1));
			// The heartbeat does not count as a change, so that the change count tells users when anything else changed
		}
	}
}

bool ModbusTcpServer::IsClientAllowed(IPAddress ip) const noexcept
{
	MutexLocker lock(mutex);
	return allowList.Allows(ip.GetV4LittleEndian());
}

ModbusCore::Connection::Status ModbusTcpServer::ProcessRequest(ModbusCore::Connection& conn) noexcept
{
	ModbusCore::AduResult result{};
	ModbusCore::Connection::Status status;
	{
		MutexLocker lock(mutex);
		status = conn.ProcessOne(store, unitIdFilter, deviceIdentity, result);
	}

	if (status == ModbusCore::Connection::Status::processed && !result.ignored)
	{
		++numRequests;
		lastRequestTime = millis();
		hadRequest = true;
		if (result.exception != ModbusCore::ExceptionCode::none)
		{
			++numExceptions;
			if (reprap.Debug(Module::Webserver))
			{
				debugPrintf("Modbus exception %u\n", (unsigned int)result.exception);
			}
		}
	}
	return status;
}

void ModbusTcpServer::ConnectionOpened() noexcept
{
	++numClients;
}

void ModbusTcpServer::ConnectionClosed() noexcept
{
	if (numClients != 0)
	{
		--numClients;
	}
}

float ModbusTcpServer::GetIdleTime() const noexcept
{
	return (hadRequest) ? (float)(millis() - lastRequestTime) * 0.001f : -1.0f;
}

// Convert a register number from a G-code into a table and 0-based address. Register numbers may be given in either of two forms:
// 1. The 5-digit (or 6-digit) form used in many PLC register maps: 40001 is the first holding register (address 0), 30001 the first input register
//    and 10001 the first discrete input. Coils can't be given this way, because 00001 etc. can't be told apart from a 0-based address.
// 2. A 0-based address, which is the address used in the Modbus protocol and the index into the object model arrays. The table is given by
//    the T parameter (0 = coils, 1 = discrete inputs, 3 = input registers, 4 = holding registers) and defaults to the holding registers.
// If both forms are mixed, e.g. T3 R40001, the T parameter must agree with the leading digit.
/*static*/ void ModbusTcpServer::GetAddress(GCodeBuffer& gb, char letter, bool allowTableParameter, Table& table, size_t& addr) THROWS(GCodeException)
{
	int tableParam = -1;
	if (allowTableParameter && gb.Seen('T'))
	{
		const uint32_t t = gb.GetUIValue();
		if (!ModbusCore::IsValidTable(t))
		{
			gb.ThrowGCodeException("T parameter must be 0 (coils), 1 (discrete inputs), 3 (input registers) or 4 (holding registers)");
		}
		tableParam = (int)t;
	}

	gb.MustSee(letter);
	const uint32_t raw = gb.GetUIValue();
	uint32_t leadingDigit = 0, offset = 0;
	if (raw >= 100001)
	{
		leadingDigit = raw / 100000;
		offset = raw % 100000;
	}
	else if (raw >= 10001)
	{
		leadingDigit = raw / 10000;
		offset = raw % 10000;
	}

	if (leadingDigit == 0)
	{
		table = (tableParam >= 0) ? (Table)tableParam : Table::holdingRegisters;
		addr = raw;
	}
	else
	{
		if (offset == 0 || !ModbusCore::IsValidTable(leadingDigit))
		{
			gb.ThrowGCodeException("register number %u is not valid", raw);
		}
		if (tableParam >= 0 && (uint32_t)tableParam != leadingDigit)
		{
			gb.ThrowGCodeException("register number %u does not agree with the T parameter", raw);
		}
		table = (Table)leadingDigit;
		addr = offset - 1;
	}

	if (addr >= ModbusCore::TableSize(table))
	{
		gb.ThrowGCodeException("register number %u is out of range", raw);
	}
}

/*static*/ void ModbusTcpServer::AppendAddress(const StringRef& reply, Table table, size_t addr) noexcept
{
	reply.catf("%u%04u", (unsigned int)table, (unsigned int)(addr + 1));
}

// Create the variable named by the V parameter, if there is one. Same as in Platform.cpp.
static Variable *_ecv_null GetResultVariable(GCodeBuffer& gb) THROWS(GCodeException)
{
	String<MaxVariableNameLength> varName;
	bool seenV = false;
	gb.TryGetQuotedString('V', varName.GetRef(), seenV, false);
	Variable *_ecv_null resultVar = nullptr;
	if (seenV)
	{
		if (!Variable::IsValidVariableName(varName.c_str()))
		{
			gb.ThrowGCodeException("variable '%s' is not a valid name", varName.c_str());
		}
		auto vset = WriteLockedPointer<VariableSet>(nullptr, &gb.GetVariables());
		Variable *_ecv_null const v = vset->Lookup(varName.c_str(), false);
		if (v != nullptr)
		{
			gb.ThrowGCodeException("variable '%s' already exists", varName.c_str());
		}
		resultVar = vset->InsertNew(varName.c_str(), ExpressionValue(), gb.CurrentFileMachineState().GetBlockNesting());
	}
	return resultVar;
}

// M586.5: configure the server. With no parameters, report the configuration and status.
//  A"list"		IP addresses or subnets allowed to connect, e.g. A"192.168.1.20,10.0.0.0/8". A"" allows any.
//  U<n>		Only answer requests for this unit id. U-1 answers any unit id (default).
//  H<reg>		Heartbeat holding register, e.g. H40004 or H3 (default 40004). H-1 disables the heartbeat.
//  D<ms>		Heartbeat interval in milliseconds (default 500).
//  W<max>		Heartbeat value after which it wraps to 0 (default 9999).
//  E<0|1>		Default byte order for strings in M260.5/M261.5: 1 = first character in the low byte (default), 0 = first character in the high byte.
GCodeResult ModbusTcpServer::Configure(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	bool seen = false;

	if (gb.Seen('A'))
	{
		String<StringLength100> list;
		gb.GetQuotedString(list.GetRef(), true);
		MutexLocker lock(mutex);
		if (!allowList.Parse(list.c_str()))
		{
			reply.printf("invalid IP address list (at most %u entries of the form a.b.c.d or a.b.c.d/n)", (unsigned int)ModbusCore::IpAllowList::MaxEntries);
			return GCodeResult::error;
		}
		seen = true;
	}

	if (gb.Seen('U'))
	{
		unitIdFilter = gb.GetLimitedIValue('U', -1, 255);
		seen = true;
	}

	if (gb.Seen('D'))
	{
		heartbeatInterval = gb.GetLimitedUIValue('D', 10, 60001);
		seen = true;
	}

	if (gb.Seen('W'))
	{
		heartbeatMax = (uint16_t)gb.GetLimitedUIValue('W', 1, 65536);
		seen = true;
	}

	if (gb.Seen('H'))
	{
		if (gb.GetIValue() < 0)
		{
			heartbeatRegister = -1;
		}
		else
		{
			Table table;
			size_t addr;
			GetAddress(gb, 'H', false, table, addr);
			if (table != Table::holdingRegisters)
			{
				reply.copy("the heartbeat must be a holding register");
				return GCodeResult::error;
			}
			lastHeartbeatTime = millis();
			heartbeatRegister = (int)addr;
		}
		seen = true;
	}

	if (gb.Seen('E'))
	{
		stringsByteSwapped = (gb.GetUIValue() != 0);
		seen = true;
	}

	if (!seen)
	{
		reply.copy("Modbus TCP server: unit id ");
		if (unitIdFilter < 0)
		{
			reply.cat("any");
		}
		else
		{
			reply.catf("%d", unitIdFilter);
		}

		{
			char listText[160];
			MutexLocker lock(mutex);
			allowList.Print(listText, sizeof(listText));
			reply.catf(", allowed clients %s", listText);
		}

		if (heartbeatRegister < 0)
		{
			reply.cat(", no heartbeat");
		}
		else
		{
			reply.cat(", heartbeat register ");
			AppendAddress(reply, Table::holdingRegisters, (size_t)heartbeatRegister);
			reply.catf(" every %" PRIu32 "ms, 0 to %u", heartbeatInterval, (unsigned int)heartbeatMax);
		}
		reply.catf(", strings %s", (stringsByteSwapped) ? "byte-swapped (E1)" : "not byte-swapped (E0)");
		reply.lcatf("Tables: %u coils, %u discrete inputs, %u input registers, %u holding registers",
						(unsigned int)ModbusCore::NumCoils, (unsigned int)ModbusCore::NumDiscreteInputs,
						(unsigned int)ModbusCore::NumInputRegisters, (unsigned int)ModbusCore::NumHoldingRegisters);
		reply.lcatf("%u client(s) connected, %" PRIu32 " requests, %" PRIu32 " exceptions, %" PRIu32 " connections refused, %" PRIu32 " taken over",
						numClients, numRequests, numExceptions, numRejected, numTakenOver);
		if (hadRequest)
		{
			reply.catf(", last request %.1fs ago", (double)GetIdleTime());
		}
	}
	return GCodeResult::ok;
}

// M260.5: write to our own tables. Unlike a Modbus client, G-code may write all four tables.
//  R<reg>		First register: 40001-style number, or 0-based address with T
//  T<table>	Table for a 0-based address: 0 = coils, 1 = discrete inputs, 3 = input registers, 4 = holding registers (default)
//  B<v>[:<v>...]	Values. Registers take -32768 to 65535 (negative values are stored as 16-bit two's complement); bits take 0 or 1.
//  D<bit>		With a single B0 or B1, clear or set just this bit (0-15) of the register, leaving the other bits alone
//  S"text"		Instead of B: ASCII text, packed two characters per register
//  E<0|1>		Byte order for S, overriding the M586.5 setting
//  L<n>		With S: write exactly n registers, filling any after the text with zeros
GCodeResult ModbusTcpServer::WriteLocal(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	Table table;
	size_t addr;
	GetAddress(gb, 'R', true, table, addr);

	uint16_t values[MaxValuesPerCommand];
	size_t numValues;
	int bitNumber = -1;

	if (gb.Seen('S'))
	{
		if (ModbusCore::IsBitTable(table))
		{
			reply.copy("text can only be written to registers");
			return GCodeResult::error;
		}
		String<2 * MaxStringRegisters> text;
		gb.GetQuotedString(text.GetRef(), true);
		const bool byteSwapped = (gb.Seen('E')) ? (gb.GetUIValue() != 0) : stringsByteSwapped;
		numValues = ModbusCore::PackString(text.c_str(), text.strlen(), byteSwapped, values, MaxStringRegisters);
		if (gb.Seen('L'))
		{
			const size_t fieldLength = gb.GetLimitedUIValue('L', 1, MaxStringRegisters + 1);
			if (fieldLength < numValues)
			{
				reply.printf("text needs %u registers but L is %u", (unsigned int)numValues, (unsigned int)fieldLength);
				return GCodeResult::error;
			}
			while (numValues < fieldLength)
			{
				values[numValues++] = 0;
			}
		}
	}
	else
	{
		gb.MustSee('B');
		int32_t intValues[MaxValuesPerCommand];
		numValues = MaxValuesPerCommand;
		gb.GetIntArray(intValues, numValues, false);
		const bool bits = ModbusCore::IsBitTable(table);
		for (size_t i = 0; i < numValues; ++i)
		{
			const int32_t v = intValues[i];
			if ((bits) ? (v != 0 && v != 1) : (v < -32768 || v > 65535))
			{
				reply.printf("value %" PRIi32 " is out of range", v);
				return GCodeResult::error;
			}
			values[i] = (uint16_t)v;
		}

		if (gb.Seen('D'))
		{
			bitNumber = (int)gb.GetLimitedUIValue('D', 16);
			if (bits || numValues != 1 || values[0] > 1)
			{
				reply.copy("D needs a register and a single B value of 0 or 1");
				return GCodeResult::error;
			}
		}
	}

	if (numValues == 0)
	{
		return GCodeResult::ok;				// e.g. S"" with no L parameter
	}
	if (addr + numValues > ModbusCore::TableSize(table))
	{
		reply.copy("too many values: the last one would be beyond ");
		AppendAddress(reply, table, ModbusCore::TableSize(table) - 1);
		return GCodeResult::error;
	}

	MutexLocker lock(mutex);
	bool changed = false;
	if (bitNumber >= 0)
	{
		const uint16_t mask = (uint16_t)(1u << bitNumber);
		const uint16_t oldValue = store.Get(table, addr);
		changed = store.Set(table, addr, (values[0] != 0) ? (uint16_t)(oldValue | mask) : (uint16_t)(oldValue & ~mask));
	}
	else
	{
		for (size_t i = 0; i < numValues; ++i)
		{
			if (store.Set(table, addr + i, values[i]))
			{
				changed = true;
			}
		}
	}
	if (changed)
	{
		store.NoteChange();
	}
	return GCodeResult::ok;
}

// M261.5: read from our own tables
//  R<reg>, T<table>	As for M260.5
//  B<n>		Read n entries (default 1). With B the result is always an array; without it, a single value.
//  D<bit>		Read just this bit (0-15) of a register, giving true or false
//  S<n>		Read n registers as text, stopping at the first zero byte
//  E<0|1>		Byte order for S, overriding the M586.5 setting
//  V"name"		Store the result in a new variable instead of displaying it
GCodeResult ModbusTcpServer::ReadLocal(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	Table table;
	size_t addr;
	GetAddress(gb, 'R', true, table, addr);
	const bool bits = ModbusCore::IsBitTable(table);

	uint32_t count = 1, bitNumber = 0, textRegisters = 0;
	bool seenB = false, seenD = false, seenS = false;
	gb.TryGetLimitedUIValue('B', count, seenB, 1, MaxValuesPerCommand + 1);
	gb.TryGetLimitedUIValue('D', bitNumber, seenD, 16);
	gb.TryGetLimitedUIValue('S', textRegisters, seenS, 1, MaxStringRegisters + 1);
	const bool byteSwapped = (gb.Seen('E')) ? (gb.GetUIValue() != 0) : stringsByteSwapped;

	if ((seenS || seenD) && bits)
	{
		reply.copy("S and D can only be used with registers");
		return GCodeResult::error;
	}
	if ((seenS && (seenB || seenD)) || (seenB && seenD))
	{
		reply.copy("use only one of B, D and S");
		return GCodeResult::error;
	}

	const size_t numToRead = (seenS) ? textRegisters : (seenD) ? 1 : count;
	if (addr + numToRead > ModbusCore::TableSize(table))
	{
		reply.copy("too many registers: the last one would be beyond ");
		AppendAddress(reply, table, ModbusCore::TableSize(table) - 1);
		return GCodeResult::error;
	}

	Variable *_ecv_null const resultVar = GetResultVariable(gb);

	uint16_t values[MaxValuesPerCommand];
	{
		MutexLocker lock(mutex);
		for (size_t i = 0; i < numToRead; ++i)
		{
			values[i] = store.Get(table, addr + i);
		}
	}

	if (resultVar == nullptr)
	{
		AppendAddress(reply, table, addr);
		if (numToRead > 1)
		{
			reply.cat('-');
			AppendAddress(reply, table, addr + numToRead - 1);
		}
	}

	if (seenS)
	{
		char text[2 * MaxStringRegisters + 1];
		ModbusCore::UnpackString(values, numToRead, byteSwapped, text, sizeof(text));
		if (resultVar != nullptr)
		{
			ExpressionValue ev;
			ev.SetStringHandle(StringHandle(text));
			resultVar->Assign(ev);
		}
		else
		{
			reply.catf(": \"%s\"", text);
		}
	}
	else if (seenD)
	{
		const bool bitValue = ((values[0] >> bitNumber) & 1u) != 0;
		if (resultVar != nullptr)
		{
			ExpressionValue ev(bitValue);
			resultVar->Assign(ev);
		}
		else
		{
			reply.catf(" bit %" PRIu32 ": %s", bitNumber, (bitValue) ? "true" : "false");
		}
	}
	else if (resultVar != nullptr)
	{
		if (seenB)
		{
			resultVar->AssignArray(numToRead, [&values, bits](size_t index) noexcept -> ExpressionValue
									{
										return (bits) ? ExpressionValue(values[index] != 0) : ExpressionValue((int32_t)values[index]);
									}
								  );
		}
		else
		{
			ExpressionValue ev = (bits) ? ExpressionValue(values[0] != 0) : ExpressionValue((int32_t)values[0]);
			resultVar->Assign(ev);
		}
	}
	else
	{
		reply.cat(':');
		for (size_t i = 0; i < numToRead; ++i)
		{
			reply.catf(" %u", (unsigned int)values[i]);
		}
	}
	return GCodeResult::ok;
}

void ModbusTcpServer::Diagnostics(const StringRef& reply) const noexcept
{
	reply.lcatf("Modbus TCP: %u client(s), %" PRIu32 " requests, %" PRIu32 " exceptions, %" PRIu32 " refused, %" PRIu32 " taken over",
				numClients, numRequests, numExceptions, numRejected, numTakenOver);
}

#endif	// SUPPORT_MODBUS_TCP

// End
