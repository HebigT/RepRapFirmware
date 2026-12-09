/*
 * ModbusCore.cpp
 *
 * Platform-independent part of the Modbus TCP server. See ModbusCore.h.
 * This file must not include any RepRapFirmware headers, so that it can be compiled and tested on a PC.
 */

#include "ModbusCore.h"
#include <cstring>

// Flash on the MB6HC is nearly full, and none of this code is speed-critical (it handles a few requests per PLC scan), so optimise it for size.
// This only affects functions defined below; the RRF headers included above keep the project-wide -O2.
#if defined(__GNUC__) && !defined(__clang__)
# pragma GCC optimize ("Os")
#endif

namespace ModbusCore
{

// Limits from the Modbus Application Protocol Specification V1.1b3
constexpr size_t MaxReadBits = 2000;					// functions 1 and 2
constexpr size_t MaxReadRegisters = 125;				// functions 3, 4 and 23 (read part)
constexpr size_t MaxWriteCoils = 1968;					// function 15
constexpr size_t MaxWriteRegisters = 123;				// function 16
constexpr size_t MaxReadWriteWriteRegisters = 121;		// function 23 (write part)

// Read Device Identification conformity level: basic identification, stream and individual access
constexpr uint8_t DeviceIdConformityLevel = 0x81;
constexpr uint8_t NumBasicDeviceIdObjects = 3;

static inline uint16_t GetU16(const uint8_t *p) noexcept
{
	return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static inline void PutU16(uint8_t *p, uint16_t val) noexcept
{
	p[0] = (uint8_t)(val >> 8);
	p[1] = (uint8_t)(val & 0xFF);
}

bool IsValidTable(unsigned int t) noexcept
{
	return t == (unsigned int)Table::coils || t == (unsigned int)Table::discreteInputs || t == (unsigned int)Table::inputRegisters || t == (unsigned int)Table::holdingRegisters;
}

size_t TableSize(Table t) noexcept
{
	switch (t)
	{
	case Table::coils:				return NumCoils;
	case Table::discreteInputs:		return NumDiscreteInputs;
	case Table::inputRegisters:		return NumInputRegisters;
	case Table::holdingRegisters:	return NumHoldingRegisters;
	default:						return 0;
	}
}

// DataStore members

DataStore::DataStore() noexcept : changeCount(0)
{
	Clear();
}

void DataStore::Clear() noexcept
{
	memset(coils, 0, sizeof(coils));
	memset(discreteInputs, 0, sizeof(discreteInputs));
	memset(inputRegisters, 0, sizeof(inputRegisters));
	memset(holdingRegisters, 0, sizeof(holdingRegisters));
}

uint16_t DataStore::Get(Table t, size_t addr) const noexcept
{
	if (addr >= TableSize(t))
	{
		return 0;
	}

	switch (t)
	{
	case Table::coils:				return (coils[addr >> 3] >> (addr & 7)) & 1u;
	case Table::discreteInputs:		return (discreteInputs[addr >> 3] >> (addr & 7)) & 1u;
	case Table::inputRegisters:		return inputRegisters[addr];
	case Table::holdingRegisters:	return holdingRegisters[addr];
	default:						return 0;
	}
}

bool DataStore::Set(Table t, size_t addr, uint16_t val) noexcept
{
	if (addr >= TableSize(t))
	{
		return false;
	}

	uint8_t *bits;
	uint16_t *regs;
	switch (t)
	{
	case Table::coils:				bits = coils; regs = nullptr; break;
	case Table::discreteInputs:		bits = discreteInputs; regs = nullptr; break;
	case Table::inputRegisters:		bits = nullptr; regs = inputRegisters; break;
	case Table::holdingRegisters:	bits = nullptr; regs = holdingRegisters; break;
	default:						return false;
	}

	if (bits != nullptr)
	{
		const uint8_t mask = (uint8_t)(1u << (addr & 7));
		const uint8_t oldByte = bits[addr >> 3];
		const uint8_t newByte = (val != 0) ? (uint8_t)(oldByte | mask) : (uint8_t)(oldByte & ~mask);
		bits[addr >> 3] = newByte;
		return newByte != oldByte;
	}

	const bool changed = (regs[addr] != val);
	regs[addr] = val;
	return changed;
}

// Request processing

static PduResult MakeException(const uint8_t *req, uint8_t *resp, ExceptionCode code) noexcept
{
	resp[0] = (uint8_t)(req[0] | 0x80);
	resp[1] = (uint8_t)code;
	return PduResult{ 2, code, false, false };
}

static PduResult MakeOk(size_t length, bool wrote, bool changed) noexcept
{
	return PduResult{ length, ExceptionCode::none, wrote, changed };
}

// Functions 1 and 2
static PduResult ReadBits(const DataStore& store, Table t, const uint8_t *req, size_t reqLength, uint8_t *resp) noexcept
{
	if (reqLength != 5)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	const size_t start = GetU16(req + 1);
	const size_t quantity = GetU16(req + 3);
	if (quantity < 1 || quantity > MaxReadBits)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	if (start + quantity > TableSize(t))
	{
		return MakeException(req, resp, ExceptionCode::illegalDataAddress);
	}

	const size_t byteCount = (quantity + 7)/8;
	resp[0] = req[0];
	resp[1] = (uint8_t)byteCount;
	memset(resp + 2, 0, byteCount);
	for (size_t i = 0; i < quantity; ++i)
	{
		if (store.GetBit(t, start + i))
		{
			resp[2 + (i >> 3)] |= (uint8_t)(1u << (i & 7));
		}
	}
	return MakeOk(2 + byteCount, false, false);
}

// Functions 3 and 4
static PduResult ReadRegisters(const DataStore& store, Table t, const uint8_t *req, size_t reqLength, uint8_t *resp) noexcept
{
	if (reqLength != 5)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	const size_t start = GetU16(req + 1);
	const size_t quantity = GetU16(req + 3);
	if (quantity < 1 || quantity > MaxReadRegisters)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	if (start + quantity > TableSize(t))
	{
		return MakeException(req, resp, ExceptionCode::illegalDataAddress);
	}

	resp[0] = req[0];
	resp[1] = (uint8_t)(2 * quantity);
	for (size_t i = 0; i < quantity; ++i)
	{
		PutU16(resp + 2 + 2 * i, store.Get(t, start + i));
	}
	return MakeOk(2 + 2 * quantity, false, false);
}

// Function 5
static PduResult WriteSingleCoil(DataStore& store, const uint8_t *req, size_t reqLength, uint8_t *resp) noexcept
{
	if (reqLength != 5)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	const size_t addr = GetU16(req + 1);
	const uint16_t value = GetU16(req + 3);
	if (value != 0xFF00 && value != 0x0000)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	if (addr >= NumCoils)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataAddress);
	}

	const bool changed = store.Set(Table::coils, addr, (value != 0) ? 1 : 0);
	memcpy(resp, req, 5);
	return MakeOk(5, true, changed);
}

// Function 6
static PduResult WriteSingleRegister(DataStore& store, const uint8_t *req, size_t reqLength, uint8_t *resp) noexcept
{
	if (reqLength != 5)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	const size_t addr = GetU16(req + 1);
	if (addr >= NumHoldingRegisters)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataAddress);
	}

	const bool changed = store.Set(Table::holdingRegisters, addr, GetU16(req + 3));
	memcpy(resp, req, 5);
	return MakeOk(5, true, changed);
}

// Function 15
static PduResult WriteMultipleCoils(DataStore& store, const uint8_t *req, size_t reqLength, uint8_t *resp) noexcept
{
	if (reqLength < 6)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	const size_t start = GetU16(req + 1);
	const size_t quantity = GetU16(req + 3);
	const size_t byteCount = req[5];
	if (quantity < 1 || quantity > MaxWriteCoils || byteCount != (quantity + 7)/8 || reqLength != 6 + byteCount)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	if (start + quantity > NumCoils)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataAddress);
	}

	bool changed = false;
	for (size_t i = 0; i < quantity; ++i)
	{
		const bool bit = ((req[6 + (i >> 3)] >> (i & 7)) & 1u) != 0;
		if (store.Set(Table::coils, start + i, bit ? 1 : 0))
		{
			changed = true;
		}
	}
	resp[0] = req[0];
	PutU16(resp + 1, (uint16_t)start);
	PutU16(resp + 3, (uint16_t)quantity);
	return MakeOk(5, true, changed);
}

// Function 16
static PduResult WriteMultipleRegisters(DataStore& store, const uint8_t *req, size_t reqLength, uint8_t *resp) noexcept
{
	if (reqLength < 6)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	const size_t start = GetU16(req + 1);
	const size_t quantity = GetU16(req + 3);
	const size_t byteCount = req[5];
	if (quantity < 1 || quantity > MaxWriteRegisters || byteCount != 2 * quantity || reqLength != 6 + byteCount)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	if (start + quantity > NumHoldingRegisters)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataAddress);
	}

	bool changed = false;
	for (size_t i = 0; i < quantity; ++i)
	{
		if (store.Set(Table::holdingRegisters, start + i, GetU16(req + 6 + 2 * i)))
		{
			changed = true;
		}
	}
	resp[0] = req[0];
	PutU16(resp + 1, (uint16_t)start);
	PutU16(resp + 3, (uint16_t)quantity);
	return MakeOk(5, true, changed);
}

// Function 22
static PduResult MaskWriteRegister(DataStore& store, const uint8_t *req, size_t reqLength, uint8_t *resp) noexcept
{
	if (reqLength != 7)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	const size_t addr = GetU16(req + 1);
	if (addr >= NumHoldingRegisters)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataAddress);
	}

	const uint16_t andMask = GetU16(req + 3);
	const uint16_t orMask = GetU16(req + 5);
	const uint16_t current = store.Get(Table::holdingRegisters, addr);
	const uint16_t result = (uint16_t)((current & andMask) | (orMask & (uint16_t)~andMask));
	const bool changed = store.Set(Table::holdingRegisters, addr, result);
	memcpy(resp, req, 7);
	return MakeOk(7, true, changed);
}

// Function 23. The write is done before the read, as the specification requires.
static PduResult ReadWriteMultipleRegisters(DataStore& store, const uint8_t *req, size_t reqLength, uint8_t *resp) noexcept
{
	if (reqLength < 10)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	const size_t readStart = GetU16(req + 1);
	const size_t readQuantity = GetU16(req + 3);
	const size_t writeStart = GetU16(req + 5);
	const size_t writeQuantity = GetU16(req + 7);
	const size_t byteCount = req[9];
	if (   readQuantity < 1 || readQuantity > MaxReadRegisters
		|| writeQuantity < 1 || writeQuantity > MaxReadWriteWriteRegisters
		|| byteCount != 2 * writeQuantity || reqLength != 10 + byteCount
	   )
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	if (readStart + readQuantity > NumHoldingRegisters || writeStart + writeQuantity > NumHoldingRegisters)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataAddress);
	}

	bool changed = false;
	for (size_t i = 0; i < writeQuantity; ++i)
	{
		if (store.Set(Table::holdingRegisters, writeStart + i, GetU16(req + 10 + 2 * i)))
		{
			changed = true;
		}
	}
	resp[0] = req[0];
	resp[1] = (uint8_t)(2 * readQuantity);
	for (size_t i = 0; i < readQuantity; ++i)
	{
		PutU16(resp + 2 + 2 * i, store.Get(Table::holdingRegisters, readStart + i));
	}
	return MakeOk(2 + 2 * readQuantity, true, changed);
}

// Append one device identification object to the response, returning the new length
static size_t AppendDeviceIdObject(uint8_t *resp, size_t length, uint8_t objectId, const DeviceIdentity& identity) noexcept
{
	const char *str = (objectId == 0) ? identity.vendorName : (objectId == 1) ? identity.productCode : identity.revision;
	if (str == nullptr)
	{
		str = "";
	}
	size_t strLength = strlen(str);
	const size_t maxStrLength = MaxPduLength - length - 2;		// room left after the object id and length bytes
	if (strLength > maxStrLength)
	{
		strLength = maxStrLength;
	}
	if (strLength > 255)
	{
		strLength = 255;
	}
	resp[length++] = objectId;
	resp[length++] = (uint8_t)strLength;
	memcpy(resp + length, str, strLength);
	return length + strLength;
}

// Function 43, MEI type 14
static PduResult ReadDeviceIdentification(const uint8_t *req, size_t reqLength, uint8_t *resp, const DeviceIdentity& identity) noexcept
{
	if (reqLength != 4)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	const uint8_t readDeviceIdCode = req[2];
	uint8_t objectId = req[3];
	if (readDeviceIdCode < 1 || readDeviceIdCode > 4)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataValue);
	}
	if (readDeviceIdCode == 4 && objectId >= NumBasicDeviceIdObjects)
	{
		return MakeException(req, resp, ExceptionCode::illegalDataAddress);
	}

	resp[0] = req[0];
	resp[1] = MeiTypeReadDeviceIdentification;
	resp[2] = readDeviceIdCode;
	resp[3] = DeviceIdConformityLevel;
	resp[4] = 0;					// more follows: no
	resp[5] = 0;					// next object id
	size_t length = 7;				// resp[6] is the number of objects, filled in below
	uint8_t numObjects = 0;
	if (readDeviceIdCode == 4)
	{
		length = AppendDeviceIdObject(resp, length, objectId, identity);
		numObjects = 1;
	}
	else
	{
		// We only have the basic objects, so regular (2) and extended (3) requests get them too.
		// An unknown starting object means start from the beginning.
		if (objectId >= NumBasicDeviceIdObjects)
		{
			objectId = 0;
		}
		for (uint8_t id = objectId; id < NumBasicDeviceIdObjects; ++id)
		{
			length = AppendDeviceIdObject(resp, length, id, identity);
			++numObjects;
		}
	}
	resp[6] = numObjects;
	return MakeOk(length, false, false);
}

PduResult ProcessPdu(DataStore& store, const uint8_t *req, size_t reqLength, uint8_t *resp, const DeviceIdentity& identity) noexcept
{
	switch ((FunctionCode)req[0])
	{
	case FunctionCode::readCoils:					return ReadBits(store, Table::coils, req, reqLength, resp);
	case FunctionCode::readDiscreteInputs:			return ReadBits(store, Table::discreteInputs, req, reqLength, resp);
	case FunctionCode::readHoldingRegisters:		return ReadRegisters(store, Table::holdingRegisters, req, reqLength, resp);
	case FunctionCode::readInputRegisters:			return ReadRegisters(store, Table::inputRegisters, req, reqLength, resp);
	case FunctionCode::writeSingleCoil:				return WriteSingleCoil(store, req, reqLength, resp);
	case FunctionCode::writeSingleRegister:			return WriteSingleRegister(store, req, reqLength, resp);
	case FunctionCode::writeMultipleCoils:			return WriteMultipleCoils(store, req, reqLength, resp);
	case FunctionCode::writeMultipleRegisters:		return WriteMultipleRegisters(store, req, reqLength, resp);
	case FunctionCode::maskWriteRegister:			return MaskWriteRegister(store, req, reqLength, resp);
	case FunctionCode::readWriteMultipleRegisters:	return ReadWriteMultipleRegisters(store, req, reqLength, resp);

	case FunctionCode::encapsulatedInterfaceTransport:
		if (reqLength >= 2 && req[1] == MeiTypeReadDeviceIdentification)
		{
			return ReadDeviceIdentification(req, reqLength, resp, identity);
		}
		return MakeException(req, resp, ExceptionCode::illegalFunction);

	default:
		// This includes the serial-line-only functions 7, 8, 11, 12 and 17, and the file record and FIFO functions 20, 21 and 24
		return MakeException(req, resp, ExceptionCode::illegalFunction);
	}
}

FrameStatus CheckFrame(const uint8_t *buf, size_t length, size_t& frameLength) noexcept
{
	frameLength = 0;
	if (length >= 4 && GetU16(buf + 2) != 0)
	{
		return FrameStatus::invalid;			// protocol identifier must be 0 for Modbus
	}
	if (length < 6)
	{
		return FrameStatus::incomplete;
	}
	const size_t lengthField = GetU16(buf + 4);	// unit id + PDU
	if (lengthField < 2 || lengthField > MaxPduLength + 1)
	{
		return FrameStatus::invalid;
	}
	frameLength = 6 + lengthField;
	return (length >= frameLength) ? FrameStatus::complete : FrameStatus::incomplete;
}

AduResult ProcessAdu(DataStore& store, const uint8_t *adu, size_t aduLength, uint8_t *resp, int unitIdFilter, const DeviceIdentity& identity) noexcept
{
	AduResult result{ 0, ExceptionCode::none, false, false, false };
	if (aduLength < MbapHeaderLength + 1)
	{
		return result;							// should not happen if CheckFrame was used
	}

	const uint8_t unitId = adu[6];
	if (unitIdFilter >= 0 && unitIdFilter <= 255 && unitId != (uint8_t)unitIdFilter)
	{
		result.ignored = true;
		return result;
	}

	const PduResult pduResult = ProcessPdu(store, adu + MbapHeaderLength, aduLength - MbapHeaderLength, resp + MbapHeaderLength, identity);
	resp[0] = adu[0];							// transaction identifier
	resp[1] = adu[1];
	resp[2] = 0;								// protocol identifier
	resp[3] = 0;
	PutU16(resp + 4, (uint16_t)(pduResult.responseLength + 1));
	resp[6] = unitId;

	result.responseLength = MbapHeaderLength + pduResult.responseLength;
	result.exception = pduResult.exception;
	result.wroteData = pduResult.wroteData;
	result.changedData = pduResult.changedData;
	if (pduResult.changedData)
	{
		store.NoteChange();
	}
	return result;
}

// Connection members

Connection::Status Connection::ProcessOne(DataStore& store, int unitIdFilter, const DeviceIdentity& identity, AduResult& result) noexcept
{
	if (TxPending() != 0)
	{
		return Status::idle;					// send the last response before processing another request
	}

	size_t frameLength;
	switch (CheckFrame(rxBuffer, rxLength, frameLength))
	{
	case FrameStatus::incomplete:
		return Status::idle;

	case FrameStatus::invalid:
		rxLength = 0;
		return Status::invalid;

	case FrameStatus::complete:
	default:
		break;
	}

	result = ProcessAdu(store, rxBuffer, frameLength, txBuffer, unitIdFilter, identity);
	txLength = result.responseLength;
	txSent = 0;

	// Remove the request from the receive buffer
	rxLength -= frameLength;
	if (rxLength != 0)
	{
		memmove(rxBuffer, rxBuffer + frameLength, rxLength);
	}
	return Status::processed;
}

void Connection::TxTaken(size_t length) noexcept
{
	txSent += length;
	if (txSent >= txLength)
	{
		txSent = txLength = 0;
	}
}

// String helpers

size_t PackString(const char *str, size_t length, bool firstCharInLowByte, uint16_t *regs, size_t maxRegs) noexcept
{
	size_t numRegs = (length + 1)/2;
	if (numRegs > maxRegs)
	{
		numRegs = maxRegs;
	}
	for (size_t i = 0; i < numRegs; ++i)
	{
		const uint8_t c0 = (uint8_t)str[2 * i];
		const uint8_t c1 = (2 * i + 1 < length) ? (uint8_t)str[2 * i + 1] : 0;
		regs[i] = (firstCharInLowByte) ? (uint16_t)(((uint16_t)c1 << 8) | c0) : (uint16_t)(((uint16_t)c0 << 8) | c1);
	}
	return numRegs;
}

size_t UnpackString(const uint16_t *regs, size_t numRegs, bool firstCharInLowByte, char *out, size_t outSize) noexcept
{
	if (outSize == 0)
	{
		return 0;
	}

	size_t numChars = 0;
	for (size_t i = 0; i < numRegs; ++i)
	{
		const uint8_t hi = (uint8_t)(regs[i] >> 8);
		const uint8_t lo = (uint8_t)(regs[i] & 0xFF);
		const uint8_t pair[2] = { (firstCharInLowByte) ? lo : hi, (firstCharInLowByte) ? hi : lo };
		for (uint8_t c : pair)
		{
			if (c == 0 || numChars + 1 >= outSize)
			{
				out[numChars] = 0;
				return numChars;
			}
			out[numChars++] = (char)c;
		}
	}
	out[numChars] = 0;
	return numChars;
}

// IpAllowList members

static inline bool IsSeparator(char c) noexcept
{
	return c == ',' || c == ' ' || c == ';' || c == '\t';
}

// Parse an unsigned decimal number no greater than maxVal, advancing p. Returns false if there is no valid number.
static bool ParseDecimal(const char *&p, unsigned int maxVal, unsigned int& val) noexcept
{
	if (*p < '0' || *p > '9')
	{
		return false;
	}
	unsigned int v = 0;
	do
	{
		v = (10 * v) + (unsigned int)(*p - '0');
		if (v > maxVal)
		{
			return false;
		}
		++p;
	} while (*p >= '0' && *p <= '9');
	val = v;
	return true;
}

bool IpAllowList::Parse(const char *str) noexcept
{
	Entry newEntries[MaxEntries];
	size_t newCount = 0;
	const char *p = str;
	for (;;)
	{
		while (IsSeparator(*p))
		{
			++p;
		}
		if (*p == 0)
		{
			break;
		}
		if (newCount == MaxEntries)
		{
			return false;
		}

		uint32_t address = 0;
		for (unsigned int octet = 0; octet < 4; ++octet)
		{
			if (octet != 0)
			{
				if (*p != '.')
				{
					return false;
				}
				++p;
			}
			unsigned int val;
			if (!ParseDecimal(p, 255, val))
			{
				return false;
			}
			address = (address << 8) | val;
		}

		unsigned int prefixLength = 32;
		if (*p == '/')
		{
			++p;
			if (!ParseDecimal(p, 32, prefixLength))
			{
				return false;
			}
		}
		if (*p != 0 && !IsSeparator(*p))
		{
			return false;
		}

		const uint32_t mask = (prefixLength == 0) ? 0 : (uint32_t)(0xFFFFFFFFu << (32 - prefixLength));
		newEntries[newCount].address = address & mask;
		newEntries[newCount].mask = mask;
		++newCount;
	}

	for (size_t i = 0; i < newCount; ++i)
	{
		entries[i] = newEntries[i];
	}
	numEntries = newCount;
	return true;
}

bool IpAllowList::Allows(uint32_t ipLittleEndian) const noexcept
{
	if (numEntries == 0)
	{
		return true;
	}
	const uint32_t address = ((ipLittleEndian & 0xFFu) << 24) | ((ipLittleEndian & 0xFF00u) << 8) | ((ipLittleEndian >> 8) & 0xFF00u) | (ipLittleEndian >> 24);
	for (size_t i = 0; i < numEntries; ++i)
	{
		if ((address & entries[i].mask) == entries[i].address)
		{
			return true;
		}
	}
	return false;
}

// Append text to a buffer, keeping it null-terminated and never overflowing it
static void Append(char *buf, size_t bufSize, size_t& pos, const char *text) noexcept
{
	while (*text != 0 && pos + 1 < bufSize)
	{
		buf[pos++] = *text++;
	}
	buf[pos] = 0;
}

static void AppendUnsigned(char *buf, size_t bufSize, size_t& pos, unsigned int val) noexcept
{
	char digits[11];
	size_t n = 0;
	do
	{
		digits[n++] = (char)('0' + (val % 10));
		val /= 10;
	} while (val != 0);
	char text[12];
	for (size_t i = 0; i < n; ++i)
	{
		text[i] = digits[n - 1 - i];
	}
	text[n] = 0;
	Append(buf, bufSize, pos, text);
}

void IpAllowList::Print(char *buf, size_t bufSize) const noexcept
{
	if (bufSize == 0)
	{
		return;
	}
	size_t pos = 0;
	buf[0] = 0;
	if (numEntries == 0)
	{
		Append(buf, bufSize, pos, "any");
		return;
	}
	for (size_t i = 0; i < numEntries; ++i)
	{
		if (i != 0)
		{
			Append(buf, bufSize, pos, ",");
		}
		for (unsigned int octet = 0; octet < 4; ++octet)
		{
			if (octet != 0)
			{
				Append(buf, bufSize, pos, ".");
			}
			AppendUnsigned(buf, bufSize, pos, (entries[i].address >> (24 - 8 * octet)) & 0xFFu);
		}
		const unsigned int prefixLength = (unsigned int)__builtin_popcount(entries[i].mask);
		if (prefixLength != 32)
		{
			Append(buf, bufSize, pos, "/");
			AppendUnsigned(buf, bufSize, pos, prefixLength);
		}
	}
}

}	// end namespace

// End
