/*
 * ModbusTcpServer.h
 *
 * Modbus TCP server: the register tables shared by all client connections, their configuration (M586.5),
 * local access from G-code (M260.5 and M261.5), the heartbeat register and the 'modbus' object model key.
 * The per-connection protocol handling is in ModbusTcpResponder. See MODBUS_TCP.md at the top of the repository.
 */

#ifndef SRC_NETWORKING_MODBUSTCP_MODBUSTCPSERVER_H_
#define SRC_NETWORKING_MODBUSTCP_MODBUSTCPSERVER_H_

#include <RepRapFirmware.h>

#if SUPPORT_MODBUS_TCP

#include <ObjectModel/ObjectModel.h>
#include <RTOSIface/RTOSIface.h>
#include <General/IPAddress.h>
#include "ModbusCore.h"

class GCodeBuffer;

class ModbusTcpServer INHERIT_OBJECT_MODEL
{
public:
	ModbusTcpServer() noexcept;
	ModbusTcpServer(const ModbusTcpServer&) = delete;

	static ModbusTcpServer& Instance() noexcept;

	void Init() noexcept;														// create the mutex; called before config.g runs
	void Spin() noexcept;														// called from the Network task, updates the heartbeat register

	// Functions used by the responders, called from the Network task
	bool IsClientAllowed(IPAddress ip) const noexcept;
	ModbusCore::Connection::Status ProcessRequest(ModbusCore::Connection& conn) noexcept;
	void ConnectionOpened() noexcept;
	void ConnectionClosed() noexcept;
	void ConnectionRejected() noexcept { ++numRejected; }
	void ConnectionTakenOver() noexcept { ++numTakenOver; }

	// G-code handlers, called from the GCodes task
	GCodeResult Configure(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException);			// M586.5
	GCodeResult WriteLocal(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException);			// M260.5
	GCodeResult ReadLocal(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException);			// M261.5

	void Diagnostics(const StringRef& reply) const noexcept;

protected:
	DECLARE_OBJECT_MODEL_WITH_ARRAYS

	// Limit how many register values we report when the tables are reported as part of a larger object, to avoid running out of output buffers.
	// To get a whole table, query it by itself, e.g. rr_model?key=modbus.holdingRegisters, and follow the 'next' field.
	size_t GetMaxElementsToReturn(const ObjectModelArrayTableEntry *entry, const ObjectExplorationContext& context) const noexcept override;

private:
	static constexpr size_t MaxValuesPerCommand = 64;							// values in one M260.5 B parameter, or registers in one M261.5 read
	static constexpr size_t MaxStringRegisters = 64;							// 128 characters
	static constexpr size_t MaxReportedElementsWhenNested = 16;

	static constexpr int DefaultHeartbeatRegister = 3;							// 40004
	static constexpr uint32_t DefaultHeartbeatInterval = 500;					// milliseconds
	static constexpr uint16_t DefaultHeartbeatMax = 9999;

	// Convert a register number from a G-code into a table and 0-based address. See the .cpp file for the accepted forms.
	static void GetAddress(GCodeBuffer& gb, char letter, bool allowTableParameter, ModbusCore::Table& table, size_t& addr) THROWS(GCodeException);

	// Append a register number to a reply in the 5-digit form, e.g. "40004"
	static void AppendAddress(const StringRef& reply, ModbusCore::Table table, size_t addr) noexcept;

	float GetIdleTime() const noexcept;

	mutable Mutex mutex;														// protects the tables, the allow list and the settings
	ModbusCore::DataStore store;
	ModbusCore::IpAllowList allowList;
	int unitIdFilter;															// -1 to answer any unit id

	// Heartbeat: a holding register that we increment every heartbeatInterval ms, wrapping to 0 after heartbeatMax
	int heartbeatRegister;														// address in the holding register table, -1 if disabled
	uint32_t heartbeatInterval;
	uint32_t lastHeartbeatTime;
	uint16_t heartbeatMax;

	bool stringsByteSwapped;													// default byte order for strings: true = first character in the low byte

	// Statistics. Only the Network task writes these; other tasks only read them, and an occasional stale value does no harm.
	uint32_t numRequests;
	uint32_t numExceptions;
	uint32_t numRejected;
	uint32_t numTakenOver;
	uint32_t lastRequestTime;
	unsigned int numClients;
	bool hadRequest;
};

#endif	// SUPPORT_MODBUS_TCP

#endif /* SRC_NETWORKING_MODBUSTCP_MODBUSTCPSERVER_H_ */
