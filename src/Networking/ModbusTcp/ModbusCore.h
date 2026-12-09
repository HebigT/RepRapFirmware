/*
 * ModbusCore.h
 *
 * Platform-independent part of the Modbus TCP server: the register tables, MBAP framing, request
 * processing and a few helpers. It uses nothing from RepRapFirmware, so that it can be unit tested on a PC
 * (see Tools/ModbusTcpTests). Nothing here is thread-safe; the caller provides the locking.
 *
 * Addresses are the 0-based protocol addresses that appear in Modbus requests. With the usual
 * "5-digit" naming, holding register 40001 is address 0 of the holding register table, coil 00001
 * is address 0 of the coil table, and so on.
 */

#ifndef SRC_NETWORKING_MODBUSTCP_MODBUSCORE_H_
#define SRC_NETWORKING_MODBUSTCP_MODBUSCORE_H_

#include <cstdint>
#include <cstddef>

namespace ModbusCore
{
	// Table sizes. Bits are packed, so the bit tables cost 1 byte per 8 entries.
	constexpr size_t NumCoils = 256;							// 0x table, 00001-00256, read/write by the client
	constexpr size_t NumDiscreteInputs = 256;					// 1x table, 10001-10256, read-only for the client
	constexpr size_t NumInputRegisters = 256;					// 3x table, 30001-30256, read-only for the client
	constexpr size_t NumHoldingRegisters = 1024;				// 4x table, 40001-41024, read/write by the client

	constexpr size_t MbapHeaderLength = 7;						// transaction id (2), protocol id (2), length (2), unit id (1)
	constexpr size_t MaxPduLength = 253;						// function code + data
	constexpr size_t MaxAduLength = MbapHeaderLength + MaxPduLength;	// 260

	// The table numbers follow the leading digit of the 5-digit addressing convention
	enum class Table : uint8_t
	{
		coils = 0,
		discreteInputs = 1,
		inputRegisters = 3,
		holdingRegisters = 4
	};

	enum class ExceptionCode : uint8_t
	{
		none = 0,
		illegalFunction = 1,
		illegalDataAddress = 2,
		illegalDataValue = 3,
		serverDeviceFailure = 4
	};

	enum class FunctionCode : uint8_t
	{
		readCoils = 1,
		readDiscreteInputs = 2,
		readHoldingRegisters = 3,
		readInputRegisters = 4,
		writeSingleCoil = 5,
		writeSingleRegister = 6,
		writeMultipleCoils = 15,
		writeMultipleRegisters = 16,
		maskWriteRegister = 22,
		readWriteMultipleRegisters = 23,
		encapsulatedInterfaceTransport = 43
	};

	constexpr uint8_t MeiTypeReadDeviceIdentification = 14;

	// Strings returned by function 43/14 (Read Device Identification)
	struct DeviceIdentity
	{
		const char *vendorName;
		const char *productCode;
		const char *revision;
	};

	// Return true if t is one of the table numbers 0, 1, 3, 4
	bool IsValidTable(unsigned int t) noexcept;

	// Return the number of entries in a table
	size_t TableSize(Table t) noexcept;

	// Return true if the table holds bits rather than 16-bit registers
	inline constexpr bool IsBitTable(Table t) noexcept { return t == Table::coils || t == Table::discreteInputs; }

	// Return true if the client may write the table
	inline constexpr bool IsClientWritable(Table t) noexcept { return t == Table::coils || t == Table::holdingRegisters; }

	// The four Modbus tables
	class DataStore
	{
	public:
		DataStore() noexcept;

		// Set every entry of every table to zero
		void Clear() noexcept;

		// Read one entry; bit tables return 0 or 1. Returns 0 if the address is out of range.
		uint16_t Get(Table t, size_t addr) const noexcept;

		// Write one entry; for bit tables any nonzero value sets the bit. Returns true if the value changed.
		// Out-of-range addresses are ignored. Does not update the change count.
		bool Set(Table t, size_t addr, uint16_t val) noexcept;

		bool GetBit(Table t, size_t addr) const noexcept { return Get(t, addr) != 0; }

		// The change count goes up by one whenever a client request or a local write changes any entry.
		// Users can poll it to find out whether anything has changed since they last looked.
		uint32_t GetChangeCount() const noexcept { return changeCount; }
		void NoteChange() noexcept { ++changeCount; }

	private:
		uint8_t coils[(NumCoils + 7)/8];
		uint8_t discreteInputs[(NumDiscreteInputs + 7)/8];
		uint16_t inputRegisters[NumInputRegisters];
		uint16_t holdingRegisters[NumHoldingRegisters];
		uint32_t changeCount;
	};

	// Result of processing one request PDU
	struct PduResult
	{
		size_t responseLength;					// length of the response PDU, always > 0
		ExceptionCode exception;				// exception code returned, or none
		bool wroteData;							// true if the request wrote to a table (even if the values did not change)
		bool changedData;						// true if the request changed at least one value
	};

	// Process one request PDU (function code followed by data) and write the response PDU, which is at most MaxPduLength bytes.
	// The request must be between 1 and MaxPduLength bytes long.
	PduResult ProcessPdu(DataStore& store, const uint8_t *req, size_t reqLength, uint8_t *resp, const DeviceIdentity& identity) noexcept;

	enum class FrameStatus : uint8_t
	{
		incomplete,								// need more bytes
		complete,								// a whole frame is available, its length is in frameLength
		invalid									// not a Modbus TCP frame; the connection should be dropped
	};

	// Check whether buf holds the start of a valid MBAP frame and whether all of it has arrived
	FrameStatus CheckFrame(const uint8_t *buf, size_t length, size_t& frameLength) noexcept;

	// Result of processing a whole ADU
	struct AduResult
	{
		size_t responseLength;					// length of the response ADU, or 0 if no response is to be sent
		ExceptionCode exception;				// exception code returned, or none
		bool wroteData;
		bool changedData;
		bool ignored;							// true if the frame was ignored because it was addressed to a different unit id
	};

	// Process a complete ADU as reported by CheckFrame. resp must have room for MaxAduLength bytes.
	// If unitIdFilter is between 0 and 255, requests for other unit ids are ignored and get no response.
	AduResult ProcessAdu(DataStore& store, const uint8_t *adu, size_t aduLength, uint8_t *resp, int unitIdFilter, const DeviceIdentity& identity) noexcept;

	// Receive and transmit buffering for one TCP connection. Requests may arrive split across several TCP segments, or several
	// requests may arrive in one segment; this class reassembles them and processes them one at a time, in order.
	class Connection
	{
	public:
		enum class Status : uint8_t
		{
			idle,								// nothing to do: no complete request, or the previous response has not been sent yet
			processed,							// processed one request; there may be a response to send
			invalid								// received data that is not Modbus TCP; the connection should be closed
		};

		Connection() noexcept { Reset(); }
		void Reset() noexcept { rxLength = txLength = txSent = 0; }

		// Received data goes in here
		uint8_t *RxSpace() noexcept { return rxBuffer + rxLength; }
		size_t RxSpaceLength() const noexcept { return sizeof(rxBuffer) - rxLength; }
		void RxCommit(size_t length) noexcept { rxLength += length; }
		size_t RxLength() const noexcept { return rxLength; }

		// Process the first complete request if there is one and the previous response has been sent
		Status ProcessOne(DataStore& store, int unitIdFilter, const DeviceIdentity& identity, AduResult& result) noexcept;

		// Response data waiting to be sent
		const uint8_t *TxData() const noexcept { return txBuffer + txSent; }
		size_t TxPending() const noexcept { return txLength - txSent; }
		void TxTaken(size_t length) noexcept;

	private:
		uint8_t rxBuffer[2 * MaxAduLength];		// room for one whole request plus the start of the next
		uint8_t txBuffer[MaxAduLength];
		size_t rxLength;
		size_t txLength;
		size_t txSent;
	};

	// Pack ASCII text into 16-bit registers, two characters per register. If the length is odd, the unused byte is zero.
	// If firstCharInLowByte is true, the first character of each pair goes in the low byte (byte-swapped), otherwise in the high byte (Modbus standard order).
	// Returns the number of registers written, which is min(ceil(length/2), maxRegs).
	size_t PackString(const char *str, size_t length, bool firstCharInLowByte, uint16_t *regs, size_t maxRegs) noexcept;

	// Unpack registers into text, stopping at the first zero byte or when the registers or the buffer run out.
	// The output is always null-terminated if outSize > 0. Returns the number of characters stored.
	size_t UnpackString(const uint16_t *regs, size_t numRegs, bool firstCharInLowByte, char *out, size_t outSize) noexcept;

	// List of IPv4 addresses or subnets that may connect
	class IpAllowList
	{
	public:
		static constexpr size_t MaxEntries = 8;

		IpAllowList() noexcept : numEntries(0) { }

		// Parse a list such as "192.168.1.10, 10.0.0.0/8". An empty string clears the list.
		// On error, returns false and leaves the list unchanged.
		bool Parse(const char *str) noexcept;

		// Return true if the address may connect. An empty list allows everyone.
		// The address is in RRF's IPAddress "little endian" form, i.e. the first octet is in the low byte.
		bool Allows(uint32_t ipLittleEndian) const noexcept;

		size_t Count() const noexcept { return numEntries; }

		// Write the list in the same form that Parse accepts, or "any" if it is empty
		void Print(char *buf, size_t bufSize) const noexcept;

	private:
		struct Entry
		{
			uint32_t address;					// first octet in the high byte
			uint32_t mask;
		};

		Entry entries[MaxEntries];
		size_t numEntries;
	};
}

#endif /* SRC_NETWORKING_MODBUSTCP_MODBUSCORE_H_ */
