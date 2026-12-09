// Unit tests for src/Networking/ModbusTcp/ModbusCore.cpp. Built and run on a PC: see Makefile in this folder.

#include "Networking/ModbusTcp/ModbusCore.h"
#include <cstdio>
#include <cstring>
#include <vector>
#include <string>

using namespace ModbusCore;

static int failures = 0;
static int checks = 0;

#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

static const DeviceIdentity identity{ "Duet3D", "RepRapFirmware", "3.7.1-modbus" };

using Bytes = std::vector<uint8_t>;

static Bytes Pdu(DataStore& store, const Bytes& req, PduResult *resultOut = nullptr)
{
	uint8_t resp[MaxPduLength];
	const PduResult r = ProcessPdu(store, req.data(), req.size(), resp, identity);
	if (resultOut != nullptr)
	{
		*resultOut = r;
	}
	return Bytes(resp, resp + r.responseLength);
}

static Bytes Exc(uint8_t fc, uint8_t code)
{
	return Bytes{ (uint8_t)(fc | 0x80), code };
}

static void TestTables()
{
	DataStore s;
	CHECK(TableSize(Table::coils) == 256);
	CHECK(TableSize(Table::discreteInputs) == 256);
	CHECK(TableSize(Table::inputRegisters) == 256);
	CHECK(TableSize(Table::holdingRegisters) == 1024);
	CHECK(IsValidTable(0) && IsValidTable(1) && !IsValidTable(2) && IsValidTable(3) && IsValidTable(4) && !IsValidTable(5));

	CHECK(s.Set(Table::holdingRegisters, 1023, 0xBEEF));
	CHECK(!s.Set(Table::holdingRegisters, 1023, 0xBEEF));			// unchanged
	CHECK(s.Get(Table::holdingRegisters, 1023) == 0xBEEF);
	CHECK(!s.Set(Table::holdingRegisters, 1024, 1));				// out of range ignored
	CHECK(s.Get(Table::holdingRegisters, 1024) == 0);

	CHECK(s.Set(Table::coils, 9, 5));								// any nonzero sets the bit
	CHECK(s.Get(Table::coils, 9) == 1);
	CHECK(s.Get(Table::coils, 8) == 0 && s.Get(Table::coils, 10) == 0);
	CHECK(s.Set(Table::coils, 9, 0));
	CHECK(s.Get(Table::coils, 9) == 0);
	CHECK(s.Set(Table::discreteInputs, 255, 1));
	CHECK(s.GetBit(Table::discreteInputs, 255));
	CHECK(s.Set(Table::inputRegisters, 0, 42));
	s.Clear();
	CHECK(s.Get(Table::inputRegisters, 0) == 0 && !s.GetBit(Table::discreteInputs, 255));
}

static void TestReadBits()
{
	DataStore s;
	// Coils 20..28 = 1,0,1,1,0,0,1,1, 1 (spec example pattern)
	const int pattern[] = { 1,0,1,1,0,0,1,1,1 };
	for (int i = 0; i < 9; ++i) { s.Set(Table::coils, 20 + i, pattern[i]); }
	CHECK((Pdu(s, { 0x01, 0x00, 20, 0x00, 9 }) == Bytes{ 0x01, 0x02, 0xCD, 0x01 }));

	s.Set(Table::discreteInputs, 0, 1);
	s.Set(Table::discreteInputs, 7, 1);
	CHECK((Pdu(s, { 0x02, 0x00, 0x00, 0x00, 0x08 }) == Bytes{ 0x02, 0x01, 0x81 }));

	CHECK(Pdu(s, { 0x01, 0x00, 0x00, 0x00, 0x00 }) == Exc(1, 3));		// quantity 0
	CHECK(Pdu(s, { 0x01, 0x00, 0x00, 0x07, 0xD1 }) == Exc(1, 3));		// quantity 2001
	CHECK(Pdu(s, { 0x01, 0x00, 0xFF, 0x00, 0x02 }) == Exc(1, 2));		// 255 + 2 > 256
	CHECK(Pdu(s, { 0x01, 0x00, 0xFF, 0x00, 0x01 }).size() == 3);		// last coil is OK
	CHECK(Pdu(s, { 0x01, 0x00, 0x00, 0x00 }) == Exc(1, 3));			// short request
}

static void TestReadRegisters()
{
	DataStore s;
	s.Set(Table::holdingRegisters, 107, 0x022B);
	s.Set(Table::holdingRegisters, 108, 0x0000);
	s.Set(Table::holdingRegisters, 109, 0x0064);
	CHECK((Pdu(s, { 0x03, 0x00, 0x6B, 0x00, 0x03 }) == Bytes{ 0x03, 0x06, 0x02, 0x2B, 0x00, 0x00, 0x00, 0x64 }));

	s.Set(Table::inputRegisters, 8, 0x000A);
	CHECK((Pdu(s, { 0x04, 0x00, 0x08, 0x00, 0x01 }) == Bytes{ 0x04, 0x02, 0x00, 0x0A }));

	CHECK(Pdu(s, { 0x03, 0x00, 0x00, 0x00, 126 }) == Exc(3, 3));		// too many
	CHECK(Pdu(s, { 0x03, 0x03, 0xFF, 0x00, 0x02 }) == Exc(3, 2));		// 1023 + 2 > 1024
	CHECK(Pdu(s, { 0x04, 0x00, 0xFF, 0x00, 0x02 }) == Exc(4, 2));		// input registers are smaller
	CHECK(Pdu(s, { 0x03, 0x00, 0x00, 0x00, 125 }).size() == 2 + 250);	// maximum read
}

static void TestWriteSingle()
{
	DataStore s;
	PduResult r;
	CHECK((Pdu(s, { 0x05, 0x00, 0xAC, 0xFF, 0x00 }, &r) == Bytes{ 0x05, 0x00, 0xAC, 0xFF, 0x00 }));
	CHECK(r.wroteData && r.changedData && s.GetBit(Table::coils, 0xAC));
	CHECK((Pdu(s, { 0x05, 0x00, 0xAC, 0xFF, 0x00 }, &r).size() == 5) && r.wroteData && !r.changedData);
	CHECK(Pdu(s, { 0x05, 0x00, 0xAC, 0x12, 0x34 }) == Exc(5, 3));		// bad value
	CHECK(Pdu(s, { 0x05, 0x01, 0x00, 0xFF, 0x00 }) == Exc(5, 2));		// coil 256 does not exist

	CHECK((Pdu(s, { 0x06, 0x00, 0x01, 0x00, 0x03 }, &r) == Bytes{ 0x06, 0x00, 0x01, 0x00, 0x03 }));
	CHECK(r.changedData && s.Get(Table::holdingRegisters, 1) == 3);
	CHECK(Pdu(s, { 0x06, 0x04, 0x00, 0x00, 0x03 }) == Exc(6, 2));		// register 1024
}

static void TestWriteMultiple()
{
	DataStore s;
	// Spec example: write 10 coils from 19: CD 01
	CHECK((Pdu(s, { 0x0F, 0x00, 0x13, 0x00, 0x0A, 0x02, 0xCD, 0x01 }) == Bytes{ 0x0F, 0x00, 0x13, 0x00, 0x0A }));
	const int expected[] = { 1,0,1,1,0,0,1,1, 1,0 };
	bool ok = true;
	for (int i = 0; i < 10; ++i) { ok = ok && (s.Get(Table::coils, 19 + i) == (uint16_t)expected[i]); }
	CHECK(ok);
	CHECK(Pdu(s, { 0x0F, 0x00, 0x13, 0x00, 0x0A, 0x01, 0xCD }) == Exc(15, 3));			// wrong byte count
	CHECK(Pdu(s, { 0x0F, 0x00, 0xFF, 0x00, 0x02, 0x01, 0x03 }) == Exc(15, 2));			// past the end

	CHECK((Pdu(s, { 0x10, 0x00, 0x01, 0x00, 0x02, 0x04, 0x00, 0x0A, 0x01, 0x02 }) == Bytes{ 0x10, 0x00, 0x01, 0x00, 0x02 }));
	CHECK(s.Get(Table::holdingRegisters, 1) == 0x000A && s.Get(Table::holdingRegisters, 2) == 0x0102);
	CHECK(Pdu(s, { 0x10, 0x00, 0x01, 0x00, 0x02, 0x03, 0x00, 0x0A, 0x01 }) == Exc(16, 3));	// wrong byte count
	CHECK(Pdu(s, { 0x10, 0x00, 0x01, 0x00, 0x02, 0x04, 0x00, 0x0A, 0x01 }) == Exc(16, 3));	// short data
	CHECK(Pdu(s, { 0x10, 0x03, 0xFF, 0x00, 0x02, 0x04, 0, 1, 0, 2 }) == Exc(16, 2));			// past the end
	Bytes big{ 0x10, 0x00, 0x00, 0x00, 124, 248 };
	big.resize(6 + 248, 0);
	CHECK(Pdu(s, big) == Exc(16, 3));																// 124 > 123
}

static void TestMaskWrite()
{
	DataStore s;
	s.Set(Table::holdingRegisters, 4, 0x12);
	CHECK((Pdu(s, { 0x16, 0x00, 0x04, 0x00, 0xF2, 0x00, 0x25 }) == Bytes{ 0x16, 0x00, 0x04, 0x00, 0xF2, 0x00, 0x25 }));
	CHECK(s.Get(Table::holdingRegisters, 4) == 0x17);				// spec example result
	CHECK(Pdu(s, { 0x16, 0x04, 0x00, 0x00, 0xF2, 0x00, 0x25 }) == Exc(22, 2));
}

static void TestReadWriteMultiple()
{
	DataStore s;
	for (int i = 0; i < 6; ++i) { s.Set(Table::holdingRegisters, 3 + i, (uint16_t)(0x00FE + i)); }
	// Write 3 registers at 14, read 6 at 3
	const Bytes resp = Pdu(s, { 0x17, 0x00, 0x03, 0x00, 0x06, 0x00, 0x0E, 0x00, 0x03, 0x06, 0x00, 0xFF, 0x00, 0xFF, 0x00, 0xFF });
	CHECK(resp.size() == 14 && resp[0] == 0x17 && resp[1] == 12 && resp[2] == 0x00 && resp[3] == 0xFE);
	CHECK(s.Get(Table::holdingRegisters, 14) == 0xFF && s.Get(Table::holdingRegisters, 16) == 0xFF);
	// Overlapping: write happens before read
	const Bytes resp2 = Pdu(s, { 0x17, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x02, 0x12, 0x34 });
	CHECK((resp2 == Bytes{ 0x17, 0x02, 0x12, 0x34 }));
	CHECK(Pdu(s, { 0x17, 0x00, 0x00, 0x00, 0x01, 0x03, 0xFF, 0x00, 0x02, 0x04, 0, 1, 0, 2 }) == Exc(23, 2));
}

static void TestUnsupported()
{
	DataStore s;
	CHECK(Pdu(s, { 0x07 }) == Exc(7, 1));
	CHECK(Pdu(s, { 0x08, 0x00, 0x00, 0x12, 0x34 }) == Exc(8, 1));
	CHECK(Pdu(s, { 0x14, 0x07 }) == Exc(0x14, 1));
	CHECK(Pdu(s, { 0x2B, 0x0D, 0x00 }) == Exc(0x2B, 1));			// MEI type 13 (CANopen)
	CHECK(Pdu(s, { 0x99 }) == Bytes({ 0x99, 0x01 }));				// function codes >= 0x80 are invalid
}

static void TestDeviceId()
{
	DataStore s;
	const Bytes r = Pdu(s, { 0x2B, 0x0E, 0x01, 0x00 });
	CHECK(r.size() > 7 && r[0] == 0x2B && r[1] == 0x0E && r[2] == 0x01 && r[3] == 0x81 && r[4] == 0 && r[6] == 3);
	CHECK(r[7] == 0 && r[8] == 6 && std::memcmp(&r[9], "Duet3D", 6) == 0);
	const Bytes r4 = Pdu(s, { 0x2B, 0x0E, 0x04, 0x02 });
	CHECK(r4[6] == 1 && r4[7] == 2 && r4[8] == std::strlen(identity.revision));
	CHECK(Pdu(s, { 0x2B, 0x0E, 0x04, 0x05 }) == Exc(0x2B, 2));
	CHECK(Pdu(s, { 0x2B, 0x0E, 0x05, 0x00 }) == Exc(0x2B, 3));
	const Bytes rUnknownStart = Pdu(s, { 0x2B, 0x0E, 0x01, 0x09 });	// unknown start object restarts at 0
	CHECK(rUnknownStart[6] == 3);
}

static void TestFraming()
{
	DataStore s;
	size_t frameLength;
	const Bytes req{ 0x12, 0x34, 0x00, 0x00, 0x00, 0x06, 0x01, 0x03, 0x00, 0x00, 0x00, 0x02 };
	CHECK(CheckFrame(req.data(), 3, frameLength) == FrameStatus::incomplete);
	CHECK(CheckFrame(req.data(), 6, frameLength) == FrameStatus::incomplete && frameLength == 12);
	CHECK(CheckFrame(req.data(), 11, frameLength) == FrameStatus::incomplete);
	CHECK(CheckFrame(req.data(), 12, frameLength) == FrameStatus::complete && frameLength == 12);
	const Bytes badProto{ 0x12, 0x34, 0x00, 0x01, 0x00, 0x06 };
	CHECK(CheckFrame(badProto.data(), 4, frameLength) == FrameStatus::invalid);
	const Bytes badLen{ 0x12, 0x34, 0x00, 0x00, 0x00, 0x01 };
	CHECK(CheckFrame(badLen.data(), 6, frameLength) == FrameStatus::invalid);
	const Bytes tooLong{ 0x12, 0x34, 0x00, 0x00, 0x00, 0xFF };
	CHECK(CheckFrame(tooLong.data(), 6, frameLength) == FrameStatus::invalid);

	s.Set(Table::holdingRegisters, 0, 0xAAAA);
	uint8_t resp[MaxAduLength];
	AduResult r = ProcessAdu(s, req.data(), req.size(), resp, -1, identity);
	CHECK(r.responseLength == 13);
	const Bytes expected{ 0x12, 0x34, 0x00, 0x00, 0x00, 0x07, 0x01, 0x03, 0x04, 0xAA, 0xAA, 0x00, 0x00 };
	CHECK(Bytes(resp, resp + r.responseLength) == expected);

	r = ProcessAdu(s, req.data(), req.size(), resp, 5, identity);	// filtered out
	CHECK(r.responseLength == 0 && r.ignored);
	r = ProcessAdu(s, req.data(), req.size(), resp, 1, identity);	// matches filter
	CHECK(r.responseLength == 13 && !r.ignored);

	// Change count only moves when data changes
	const uint32_t before = s.GetChangeCount();
	const Bytes write{ 0x00, 0x01, 0x00, 0x00, 0x00, 0x06, 0xFF, 0x06, 0x00, 0x05, 0x12, 0x34 };
	r = ProcessAdu(s, write.data(), write.size(), resp, -1, identity);
	CHECK(r.changedData && s.GetChangeCount() == before + 1);
	r = ProcessAdu(s, write.data(), write.size(), resp, -1, identity);
	CHECK(r.wroteData && !r.changedData && s.GetChangeCount() == before + 1);
}

static void TestStrings()
{
	uint16_t regs[8] = { 0 };
	// Byte-swapped ("first char in low byte"): "AB" -> 0x4241
	CHECK(PackString("ABCDE", 5, true, regs, 8) == 3);
	CHECK(regs[0] == 0x4241 && regs[1] == 0x4443 && regs[2] == 0x0045);
	char out[16];
	CHECK(UnpackString(regs, 3, true, out, sizeof(out)) == 5 && std::strcmp(out, "ABCDE") == 0);

	// Standard order: "AB" -> 0x4142
	CHECK(PackString("ABCD", 4, false, regs, 8) == 2);
	CHECK(regs[0] == 0x4142 && regs[1] == 0x4344);
	CHECK(UnpackString(regs, 2, false, out, sizeof(out)) == 4 && std::strcmp(out, "ABCD") == 0);

	// Truncation by register count and by buffer size
	CHECK(PackString("ABCDEFGH", 8, true, regs, 2) == 2);
	CHECK(UnpackString(regs, 2, true, out, 3) == 2 && std::strcmp(out, "AB") == 0);

	// Stops at a zero byte
	regs[0] = 0x4241; regs[1] = 0x0043; regs[2] = 0x4545;
	CHECK(UnpackString(regs, 3, true, out, sizeof(out)) == 3 && std::strcmp(out, "ABC") == 0);
	CHECK(PackString("", 0, true, regs, 8) == 0);
}

static uint32_t IpLe(unsigned a, unsigned b, unsigned c, unsigned d)
{
	return a | (b << 8) | (c << 16) | (d << 24);
}

static void TestAllowList()
{
	IpAllowList l;
	char buf[128];
	CHECK(l.Allows(IpLe(1, 2, 3, 4)));								// empty allows all
	l.Print(buf, sizeof(buf));
	CHECK(std::strcmp(buf, "any") == 0);

	CHECK(l.Parse("192.168.1.10, 10.0.0.0/8"));
	CHECK(l.Count() == 2);
	CHECK(l.Allows(IpLe(192, 168, 1, 10)));
	CHECK(!l.Allows(IpLe(192, 168, 1, 11)));
	CHECK(l.Allows(IpLe(10, 200, 3, 4)));
	CHECK(!l.Allows(IpLe(11, 0, 0, 1)));
	l.Print(buf, sizeof(buf));
	CHECK(std::strcmp(buf, "192.168.1.10,10.0.0.0/8") == 0);

	CHECK(!l.Parse("192.168.1"));									// errors leave the list unchanged
	CHECK(!l.Parse("192.168.1.256"));
	CHECK(!l.Parse("192.168.1.1/33"));
	CHECK(!l.Parse("192.168.1.1x"));
	CHECK(!l.Parse("1.1.1.1,2.2.2.2,3.3.3.3,4.4.4.4,5.5.5.5,6.6.6.6,7.7.7.7,8.8.8.8,9.9.9.9"));
	CHECK(l.Count() == 2);

	CHECK(l.Parse("172.16.5.9/16"));								// host bits are masked off
	l.Print(buf, sizeof(buf));
	CHECK(std::strcmp(buf, "172.16.0.0/16") == 0);
	CHECK(l.Allows(IpLe(172, 16, 200, 1)));

	CHECK(l.Parse("0.0.0.0/0"));
	CHECK(l.Allows(IpLe(8, 8, 8, 8)));
	CHECK(l.Parse(""));
	CHECK(l.Count() == 0 && l.Allows(IpLe(8, 8, 8, 8)));

	l.Parse("192.168.100.100");
	l.Print(buf, 8);												// truncated safely
	CHECK(std::strlen(buf) == 7);
}

int main()
{
	TestTables();
	TestReadBits();
	TestReadRegisters();
	TestWriteSingle();
	TestWriteMultiple();
	TestMaskWrite();
	TestReadWriteMultiple();
	TestUnsupported();
	TestDeviceId();
	TestFraming();
	TestStrings();
	TestAllowList();
	std::printf("%d checks, %d failures\n", checks, failures);
	return (failures == 0) ? 0 : 1;
}
