// A minimal Modbus TCP server for a PC, built from the same ModbusCore code as the firmware.
// It is only for testing: single-threaded, poll() based.
//
// Usage: host_server [port] [unit-id-filter]
// Prints "PORT <n>" on stdout once it is listening (port 0 picks a free port).
// Input registers are preset to 1000 + address, and every third discrete input is set, so that clients can check reads of the read-only tables.

#include "Networking/ModbusTcp/ModbusCore.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <memory>
#include <poll.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>

using namespace ModbusCore;

struct Client
{
	int fd;
	std::unique_ptr<Connection> conn;
};

int main(int argc, char **argv)
{
	const int port = (argc > 1) ? std::atoi(argv[1]) : 0;
	const int unitFilter = (argc > 2) ? std::atoi(argv[2]) : -1;
	const DeviceIdentity identity{ "Duet3D", "RepRapFirmware", "host-test" };

	DataStore store;
	for (size_t i = 0; i < NumInputRegisters; ++i)
	{
		store.Set(Table::inputRegisters, i, (uint16_t)(1000 + i));
	}
	for (size_t i = 0; i < NumDiscreteInputs; i += 3)
	{
		store.Set(Table::discreteInputs, i, 1);
	}

	const int listenFd = socket(AF_INET, SOCK_STREAM, 0);
	int one = 1;
	setsockopt(listenFd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
	sockaddr_in addr{};
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	addr.sin_port = htons((uint16_t)port);
	if (bind(listenFd, (sockaddr *)&addr, sizeof(addr)) != 0 || listen(listenFd, 4) != 0)
	{
		std::perror("bind/listen");
		return 1;
	}
	socklen_t len = sizeof(addr);
	getsockname(listenFd, (sockaddr *)&addr, &len);
	std::printf("PORT %d\n", ntohs(addr.sin_port));
	std::fflush(stdout);

	std::vector<Client> clients;
	for (;;)
	{
		std::vector<pollfd> fds;
		fds.push_back({ listenFd, POLLIN, 0 });
		for (const Client& c : clients)
		{
			fds.push_back({ c.fd, (short)(POLLIN | ((c.conn->TxPending() != 0) ? POLLOUT : 0)), 0 });
		}
		if (poll(fds.data(), fds.size(), 1000) < 0)
		{
			std::perror("poll");
			return 1;
		}

		if (fds[0].revents & POLLIN)
		{
			const int fd = accept(listenFd, nullptr, nullptr);
			if (fd >= 0)
			{
				setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
				clients.push_back({ fd, std::make_unique<Connection>() });
			}
		}

		for (size_t i = 0; i < clients.size(); )
		{
			Client& c = clients[i];
			bool closeIt = false;
			const short revents = (i + 1 < fds.size() && fds[i + 1].fd == c.fd) ? fds[i + 1].revents : 0;

			if (revents & (POLLIN | POLLHUP | POLLERR))
			{
				if (c.conn->RxSpaceLength() != 0)
				{
					const ssize_t n = recv(c.fd, c.conn->RxSpace(), c.conn->RxSpaceLength(), 0);
					if (n <= 0)
					{
						closeIt = true;
					}
					else
					{
						c.conn->RxCommit((size_t)n);
					}
				}
			}

			// Process and send as the firmware responder does: one request at a time, each response sent before the next request
			while (!closeIt)
			{
				while (c.conn->TxPending() != 0)
				{
					const ssize_t n = send(c.fd, c.conn->TxData(), c.conn->TxPending(), MSG_NOSIGNAL);
					if (n <= 0)
					{
						break;
					}
					c.conn->TxTaken((size_t)n);
				}
				AduResult result;
				const Connection::Status status = c.conn->ProcessOne(store, unitFilter, identity, result);
				if (status == Connection::Status::invalid)
				{
					closeIt = true;
				}
				else if (status == Connection::Status::idle)
				{
					break;
				}
			}

			if (closeIt)
			{
				close(c.fd);
				clients.erase(clients.begin() + (std::ptrdiff_t)i);
			}
			else
			{
				++i;
			}
		}
	}
}
