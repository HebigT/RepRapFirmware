/*
 * ModbusTcpResponder.h
 *
 * Network responder that serves one Modbus TCP client connection. The register tables are in ModbusTcpServer.
 */

#ifndef SRC_NETWORKING_MODBUSTCP_MODBUSTCPRESPONDER_H_
#define SRC_NETWORKING_MODBUSTCP_MODBUSTCPRESPONDER_H_

#include <Networking/NetworkResponder.h>

#if SUPPORT_MODBUS_TCP

#include "ModbusCore.h"

class ModbusTcpResponder : public NetworkResponder
{
public:
	explicit ModbusTcpResponder(NetworkResponder *_ecv_from _ecv_null n) noexcept;

	bool Spin() noexcept override;																// do some work, returning true if we did anything significant
	bool TryAccept(Socket *_ecv_from s, NetworkProtocol protocol) noexcept override;			// ask the responder to accept this connection, returns true if it did
	void TryTerminate(NetworkProtocol protocol, const NetworkInterface *_ecv_from interface) noexcept override;	// terminate the responder if it is serving the specified protocol on the specified interface
	void Diagnostics(const StringRef& reply) const noexcept override;

protected:
	void ConnectionLost() noexcept override;

private:
	// When all connections are in use and another client connects, the connection that has been idle longest is dropped
	// in favour of the new one, provided that it has been idle for at least this long. This lets a client that restarts
	// without closing its old connection (e.g. after a crash or a cable fault) get back in.
	static constexpr uint32_t TakeoverIdleTime = 10000;

	static bool AnyFree() noexcept;
	bool IsLongestIdle() const noexcept;
	bool SendPending() noexcept;

	ModbusCore::Connection conn;
	uint32_t lastActivityTime;

	static ModbusTcpResponder *_ecv_null instances[NumModbusTcpConnections];
	static size_t numInstances;
};

#endif	// SUPPORT_MODBUS_TCP

#endif /* SRC_NETWORKING_MODBUSTCP_MODBUSTCPRESPONDER_H_ */
