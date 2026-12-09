#!/usr/bin/env python3
"""End-to-end test of the Modbus TCP core over real sockets.

Starts host_server (built from the same ModbusCore code as the firmware) and talks to it with a small
Modbus TCP client written here from the specification, so that no third-party package is needed.

The same client can be pointed at a real Duet:  python3 test_e2e.py --host 192.168.1.50 --port 502
Against a Duet only the tests that do not depend on host_server's preset data are run, and holding
registers 900-1023 and coils 200-255 are overwritten.
"""

import argparse
import socket
import struct
import subprocess
import sys
import time

failures = 0
checks = 0


def check(cond, what):
    global failures, checks
    checks += 1
    if not cond:
        failures += 1
        print(f"FAIL: {what}")


class Client:
    def __init__(self, host, port, unit=1, timeout=2.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.unit = unit
        self.tid = 0

    def close(self):
        self.sock.close()

    def frame(self, pdu, unit=None, tid=None):
        if tid is None:
            self.tid = (self.tid + 1) & 0xFFFF
            tid = self.tid
        return struct.pack(">HHHB", tid, 0, len(pdu) + 1, self.unit if unit is None else unit) + pdu

    def recv_exact(self, n):
        data = b""
        while len(data) < n:
            chunk = self.sock.recv(n - len(data))
            if not chunk:
                raise ConnectionError("connection closed")
            data += chunk
        return data

    def recv_adu(self):
        hdr = self.recv_exact(7)
        tid, proto, length, unit = struct.unpack(">HHHB", hdr)
        pdu = self.recv_exact(length - 1)
        return tid, proto, unit, pdu

    def request(self, pdu, unit=None):
        self.sock.sendall(self.frame(pdu, unit))
        tid, proto, unit_back, resp = self.recv_adu()
        check(tid == self.tid, f"transaction id echoed ({tid} vs {self.tid})")
        check(proto == 0, "protocol id 0")
        return resp

    # Convenience wrappers
    def read_holding(self, addr, qty):
        r = self.request(struct.pack(">BHH", 3, addr, qty))
        if r[0] != 3:
            return r
        return list(struct.unpack(f">{qty}H", r[2:]))

    def read_input(self, addr, qty):
        r = self.request(struct.pack(">BHH", 4, addr, qty))
        return list(struct.unpack(f">{qty}H", r[2:])) if r[0] == 4 else r

    def read_bits(self, fc, addr, qty):
        r = self.request(struct.pack(">BHH", fc, addr, qty))
        if r[0] != fc:
            return r
        return [(r[2 + i // 8] >> (i % 8)) & 1 for i in range(qty)]

    def write_registers(self, addr, values):
        return self.request(struct.pack(f">BHHB{len(values)}H", 16, addr, len(values), 2 * len(values), *values))

    def write_coils(self, addr, bits):
        data = bytearray((len(bits) + 7) // 8)
        for i, b in enumerate(bits):
            if b:
                data[i // 8] |= 1 << (i % 8)
        return self.request(struct.pack(">BHHB", 15, addr, len(bits), len(data)) + bytes(data))


def pack_string_swapped(s):
    """First character in the low byte, as the PLC software expects"""
    b = s.encode("ascii")
    if len(b) % 2:
        b += b"\0"
    return [b[i] | (b[i + 1] << 8) for i in range(0, len(b), 2)]


def run_common_tests(host, port):
    c = Client(host, port)

    # Holding registers: write then read back, including the last register of the table
    check(c.write_registers(1000, [1, 2, 3, 0xFFFF]) == struct.pack(">BHH", 16, 1000, 4), "FC16 response")
    check(c.read_holding(1000, 4) == [1, 2, 3, 0xFFFF], "FC3 read back")
    c.write_registers(1023, [0xFEED])
    check(c.read_holding(1023, 1) == [0xFEED], "FC3 last register")
    check(c.request(struct.pack(">BHH", 3, 1023, 2)) == bytes([0x83, 0x02]), "FC3 past the end -> exception 2")
    check(c.request(struct.pack(">BHH", 3, 0, 126)) == bytes([0x83, 0x03]), "FC3 too many -> exception 3")

    # Single register write and mask write
    check(c.request(struct.pack(">BHH", 6, 990, 0x0012)) == struct.pack(">BHH", 6, 990, 0x0012), "FC6 echo")
    check(c.request(struct.pack(">BHHH", 22, 990, 0x00F2, 0x0025)) == struct.pack(">BHHH", 22, 990, 0x00F2, 0x0025), "FC22 echo")
    check(c.read_holding(990, 1) == [0x0017], "FC22 result")

    # Read/write multiple
    r = c.request(struct.pack(">BHHHHB2H", 23, 990, 1, 991, 2, 4, 0xAAAA, 0xBBBB))
    check(r == struct.pack(">BBH", 23, 2, 0x0017), "FC23 read part")
    check(c.read_holding(991, 2) == [0xAAAA, 0xBBBB], "FC23 write part")

    # Coils
    check(c.request(struct.pack(">BHH", 5, 255, 0xFF00)) == struct.pack(">BHH", 5, 255, 0xFF00), "FC5 echo")
    check(c.read_bits(1, 255, 1) == [1], "FC1 after FC5")
    pattern = [1, 0, 1, 1, 0, 0, 1, 1, 1, 0]
    check(c.write_coils(200, pattern) == struct.pack(">BHH", 15, 200, 10), "FC15 response")
    check(c.read_bits(1, 200, 10) == pattern, "FC1 read back")
    check(c.request(struct.pack(">BHH", 5, 256, 0xFF00)) == bytes([0x85, 0x02]), "FC5 coil 256 -> exception 2")

    # A serial number packed the way the PLC software expects (byte-swapped, no padding)
    sn = "SN-2026-0042X"
    regs = pack_string_swapped(sn)
    c.write_registers(950, regs)
    back = c.read_holding(950, len(regs))
    text = b"".join(bytes([v & 0xFF, v >> 8]) for v in back).rstrip(b"\0").decode()
    check(text == sn, f"serial number round trip ({text!r})")

    # Device identification
    r = c.request(bytes([0x2B, 0x0E, 0x01, 0x00]))
    check(r[:4] == bytes([0x2B, 0x0E, 0x01, 0x81]) and r[6] == 3 and b"Duet3D" in r, "FC43/14 basic identification")

    # Unsupported function
    check(c.request(bytes([0x08, 0x00, 0x00, 0x12, 0x34])) == bytes([0x88, 0x01]), "FC8 -> exception 1")

    # A request split into single bytes
    req = c.frame(struct.pack(">BHH", 3, 1000, 2))
    for b in req:
        c.sock.sendall(bytes([b]))
        time.sleep(0.002)
    tid, _, _, pdu = c.recv_adu()
    check(tid == c.tid and pdu == struct.pack(">BB2H", 3, 4, 1, 2), "request split into single bytes")

    # Three requests in one segment, answered in order
    reqs = [c.frame(struct.pack(">BHH", 3, 1000 + i, 1)) for i in range(3)]
    first_tid = c.tid - 2
    c.sock.sendall(b"".join(reqs))
    for i in range(3):
        tid, _, _, pdu = c.recv_adu()
        check(tid == first_tid + i and pdu == struct.pack(">BBH", 3, 2, i + 1), f"pipelined request {i}")

    # Two clients at once
    c2 = Client(host, port)
    check(c2.read_holding(1000, 1) == [1], "second client reads")
    check(c.read_holding(1001, 1) == [2], "first client still works")
    c2.close()

    # A frame with a non-zero protocol id must make the server drop the connection
    c.sock.sendall(struct.pack(">HHHB", 1, 5, 6, 1) + struct.pack(">BHH", 3, 0, 1))
    try:
        data = c.sock.recv(16)
        check(data == b"", "connection closed after bad protocol id")
    except (ConnectionResetError, socket.timeout) as e:
        check(isinstance(e, ConnectionResetError), "connection closed after bad protocol id (reset)")
    c.close()


def run_host_only_tests(host, port):
    c = Client(host, port)
    check(c.read_input(0, 3) == [1000, 1001, 1002], "FC4 preset input registers")
    check(c.read_input(255, 1) == [1255], "FC4 last input register")
    check(c.request(struct.pack(">BHH", 4, 256, 1)) == bytes([0x84, 0x02]), "FC4 past the end")
    check(c.read_bits(2, 0, 7) == [1, 0, 0, 1, 0, 0, 1], "FC2 preset discrete inputs")
    # Writes to read-only tables are not possible: there is no function code for them, so nothing to test here
    c.close()


def run_unit_filter_test(server_path):
    proc = subprocess.Popen([server_path, "0", "7"], stdout=subprocess.PIPE, text=True)
    try:
        port = int(proc.stdout.readline().split()[1])
        c = Client("127.0.0.1", port, unit=7, timeout=0.5)
        check(c.read_holding(0, 1) == [0], "unit filter: matching unit answered")
        c.sock.sendall(c.frame(struct.pack(">BHH", 3, 0, 1), unit=8))
        try:
            c.sock.recv(16)
            check(False, "unit filter: other unit must get no response")
        except socket.timeout:
            check(True, "unit filter: other unit ignored")
        c.close()
    finally:
        proc.kill()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("server", nargs="?", help="path to host_server; omit when using --host")
    ap.add_argument("--host", help="test a real server instead of starting host_server")
    ap.add_argument("--port", type=int, default=502)
    args = ap.parse_args()

    if args.host:
        run_common_tests(args.host, args.port)
    else:
        proc = subprocess.Popen([args.server], stdout=subprocess.PIPE, text=True)
        try:
            port = int(proc.stdout.readline().split()[1])
            run_common_tests("127.0.0.1", port)
            run_host_only_tests("127.0.0.1", port)
        finally:
            proc.kill()
        run_unit_filter_test(args.server)

    print(f"{checks} checks, {failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
