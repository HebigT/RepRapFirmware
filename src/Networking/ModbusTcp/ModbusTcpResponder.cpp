/*
 * ModbusTcpResponder.cpp
 *
 * See ModbusTcpResponder.h. All functions here run in the Network task, apart from TryTerminate which may be called from the Main task.
 */

#include "ModbusTcpResponder.h"

#if SUPPORT_MODBUS_TCP

#include "ModbusTcpServer.h"
#include <Networking/Socket.h>
#include <General/IP4String.h>

// Flash on the MB6HC is nearly full, and none of this code is speed-critical (it handles a few requests per PLC scan), so optimise it for size.
// This only affects functions defined below; the RRF headers included above keep the project-wide -O2.
#if defined(__GNUC__) && !defined(__clang__)
# pragma GCC optimize ("Os")
#endif

ModbusTcpResponder *_ecv_null ModbusTcpResponder::instances[NumModbusTcpConnections] = { nullptr };
size_t ModbusTcpResponder::numInstances = 0;

ModbusTcpResponder::ModbusTcpResponder(NetworkResponder *_ecv_from _ecv_null n) noexcept
	: NetworkResponder(n), lastActivityTime(0)
{
	if (numInstances < NumModbusTcpConnections)
	{
		instances[numInstances++] = this;
	}
}

/*static*/ bool ModbusTcpResponder::AnyFree() noexcept
{
	for (size_t i = 0; i < numInstances; ++i)
	{
		if (instances[i]->responderState == ResponderState::free)
		{
			return true;
		}
	}
	return false;
}

// Return true if no other connection has been idle for longer than this one
bool ModbusTcpResponder::IsLongestIdle() const noexcept
{
	const uint32_t now = millis();
	const uint32_t myIdleTime = now - lastActivityTime;
	for (size_t i = 0; i < numInstances; ++i)
	{
		const ModbusTcpResponder *const other = instances[i];
		if (other != this && other->responderState != ResponderState::free && now - other->lastActivityTime > myIdleTime)
		{
			return false;
		}
	}
	return true;
}

// Ask the responder to accept this connection, returns true if it did
bool ModbusTcpResponder::TryAccept(Socket *_ecv_from s, NetworkProtocol protocol) noexcept
{
	if (protocol != ModbusTcpProtocol)
	{
		return false;
	}

	ModbusTcpServer& server = ModbusTcpServer::Instance();
	if (responderState != ResponderState::free)
	{
		// All our connections may be in use by clients that have gone away without closing them. If so, the one that has been idle longest
		// gives way to the new connection. Only one responder will agree to this; if it isn't us, or nobody qualifies, the socket times out.
		if (AnyFree() || !IsLongestIdle() || millis() - lastActivityTime < TakeoverIdleTime)
		{
			return false;
		}
	}

	if (!server.IsClientAllowed(s->GetRemoteIP()))
	{
		// Not on the allow list. Claim the connection so that it is not left waiting for a responder, and abort it.
		// This is checked before dropping an idle connection, so that a refused client cannot push out an allowed one.
		if (reprap.Debug(Module::Webserver))
		{
			debugPrintf("Modbus connection from %s refused\n", IP4String(s->GetRemoteIP()).c_str());
		}
		s->Terminate();
		server.ConnectionRejected();
		return true;
	}

	if (responderState != ResponderState::free)
	{
		if (reprap.Debug(Module::Webserver))
		{
			debugPrintf("Modbus connection from %s idle for %" PRIu32 "ms, dropping it for a new connection\n", IP4String(GetRemoteIP()).c_str(), millis() - lastActivityTime);
		}
		ConnectionLost();
		server.ConnectionTakenOver();
	}

	skt = s;
	conn.Reset();
	lastActivityTime = millis();
	responderState = ResponderState::reading;
	server.ConnectionOpened();
	if (reprap.Debug(Module::Webserver))
	{
		debugPrintf("Modbus connection from %s accepted\n", IP4String(s->GetRemoteIP()).c_str());
	}
	return true;
}

// This is called to force termination if we implement the specified protocol
void ModbusTcpResponder::TryTerminate(NetworkProtocol protocol, const NetworkInterface *_ecv_from interface) noexcept
{
	if (responderState != ResponderState::free && (protocol == ModbusTcpProtocol || protocol == AnyProtocol) && skt != nullptr && skt->GetInterface() == interface)
	{
		terminateResponder = true;					// tell the responder to terminate, which it will do in the Network task
	}
}

void ModbusTcpResponder::ConnectionLost() noexcept
{
	if (responderState != ResponderState::free)
	{
		ModbusTcpServer::Instance().ConnectionClosed();
	}
	conn.Reset();
	NetworkResponder::ConnectionLost();				// this terminates the socket and sets the state to free
}

// Send as much of the pending response as the socket will take. Returns false if the connection has gone.
bool ModbusTcpResponder::SendPending() noexcept
{
	while (conn.TxPending() != 0)
	{
		const size_t sent = skt->Send(conn.TxData(), conn.TxPending());
		if (sent == 0)
		{
			if (!skt->CanSend())
			{
				ConnectionLost();
				return false;
			}
			break;									// the socket's send buffer is full, try again later
		}
		conn.TxTaken(sent);
	}
	return true;
}

// Do some work, returning true if we did anything significant
bool ModbusTcpResponder::Spin() noexcept
{
	if (terminateResponder)
	{
		terminateResponder = false;
		ConnectionLost();
		return true;
	}

	if (responderState != ResponderState::reading)
	{
		return false;
	}

	// Finish sending the previous response first
	bool didSomething = false;
	if (conn.TxPending() != 0)
	{
		const size_t pendingBefore = conn.TxPending();
		if (!SendPending())
		{
			return true;
		}
		didSomething = (conn.TxPending() != pendingBefore);
		if (conn.TxPending() != 0)
		{
			return didSomething;
		}
	}

	// Collect whatever has arrived
	const uint8_t *_ecv_array data;
	size_t length;
	while (conn.RxSpaceLength() != 0 && skt->ReadBuffer(data, length))
	{
		const size_t n = min<size_t>(length, conn.RxSpaceLength());
		memcpy(conn.RxSpace(), data, n);
		conn.RxCommit(n);
		skt->Taken(n);
		didSomething = true;
	}

	// Process one request and start sending the response
	switch (ModbusTcpServer::Instance().ProcessRequest(conn))
	{
	case ModbusCore::Connection::Status::processed:
		lastActivityTime = millis();
		(void)SendPending();						// if the connection has gone, SendPending has already cleaned up
		return true;

	case ModbusCore::Connection::Status::invalid:
		if (reprap.Debug(Module::Webserver))
		{
			debugPrintf("Modbus: invalid frame from %s, closing connection\n", IP4String(GetRemoteIP()).c_str());
		}
		ConnectionLost();
		return true;

	case ModbusCore::Connection::Status::idle:
	default:
		break;
	}

	if (!didSomething && !skt->CanRead())
	{
		// The client has closed the connection and we have nothing left to do for it
		ConnectionLost();
		return true;
	}
	return didSomething;
}

void ModbusTcpResponder::Diagnostics(const StringRef& reply) const noexcept
{
	reply.catf(" Modbus(%d)", (int)responderState);
}

#endif	// SUPPORT_MODBUS_TCP

// End
