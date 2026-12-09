# Modbus TCP server for the Duet 3 MB6HC

This fork of RepRapFirmware 3.7.1 adds a Modbus TCP **server** on the Duet 3 MB6HC's Ethernet port, so that a Modbus TCP client (for example PC software that already talks to a PLC) can read and write registers on the Duet. The register map is meant to be laid out (and given names) in a DWC plugin. The firmware only provides the four standard tables, a heartbeat, and G-code and object model access.

It works in standalone mode only, because in SBC mode the board's Ethernet port isn't used.

## Contents

- [Quick start](#quick-start)
- [Register tables and addressing](#register-tables-and-addressing)
- [Commands](#commands): M586 P5, M586.5, M260.5, M261.5
- [Object model](#object-model)
- [Heartbeat](#heartbeat)
- [Reacting to the client: triggers and daemon.g](#reacting-to-the-client-triggers-and-daemong)
- [Connections](#connections)
- [Supported function codes](#supported-function-codes)
- [Building and testing](#building-and-testing)
- [Limitations](#limitations)

## Quick start

Add to `config.g` after the network section (`M552 S1` etc.):

```gcode
M586 P5 S1                            ; enable the Modbus TCP server on port 502
M586.5 A"192.168.1.20"                ; optional: only accept connections from the PC running the client software
```

That's all you need. The heartbeat is already running (holding register 40004 counts 0 to 9999, one step every 500 ms, as in the PLC). Send `M586.5` with no parameters to see the configuration and the connection statistics, and `M586` to check that MODBUS is enabled on port 502.

From a macro or the console:

```gcode
M260.5 R40101 B1                      ; write 1 to holding register 40101
M260.5 R40120 S"SN-2026-0042" L8      ; write a serial number into 40120-40127 (byte-swapped, zero-filled to 8 registers)
M261.5 R40101                         ; show holding register 40101
echo modbus.holdingRegisters[100]     ; the same register from the object model (index = 40101 - 40001)
```

## Register tables and addressing

| Table | 5-digit range | Size | Client access | G-code access | Object model |
|---|---|---|---|---|---|
| Coils | 00001-00256 | 256 | read/write (FC 1, 5, 15) | read/write | `modbus.coils[]` (true/false) |
| Discrete inputs | 10001-10256 | 256 | read only (FC 2) | read/write | `modbus.discreteInputs[]` (true/false) |
| Input registers | 30001-30256 | 256 | read only (FC 4) | read/write | `modbus.inputRegisters[]` (0-65535) |
| Holding registers | 40001-41024 | 1024 | read/write (FC 3, 6, 16, 22, 23) | read/write | `modbus.holdingRegisters[]` (0-65535) |

All tables start at zero after a reset.

There are three ways of numbering a register, and they all refer to the same register:

| | Holding register "40004" | Notes |
|---|---|---|
| 5-digit number (register maps, DWC plugin) | 40004 | first register is 40001 |
| Address in the Modbus request (0-based) | 3 | what the client software actually sends |
| PLC tag `MBTU_MB_4xx[n]` | `MBTU_MB_4xx[3]` | the AOI array index is the 0-based address |
| Object model index | `modbus.holdingRegisters[3]` | |
| G-code `R` parameter | `R40004` or `R3` | both forms are accepted, see below |

In M260.5 and M261.5 (and in M586.5 H), `R` takes either form:
- **5-digit (or 6-digit) number:** the leading digit selects the table. `R40004` is holding register address 3, `R30001` is input register 0, `R10001` is discrete input 0. `400004` works as well.
- **0-based address:** `R` is the address, and `T` selects the table: `T0` coils, `T1` discrete inputs, `T3` input registers, `T4` holding registers. The default is `T4`. Coils can only be addressed this way, because 00001 can't be told apart from address 1.

If you give both, they must agree: `T3 R30001` is fine, `T4 R30001` is an error.

## Commands

### M586 P5: enable or disable the server

```gcode
M586 P5 S1          ; enable on port 502
M586 P5 S1 R1502    ; enable on another port
M586 P5 S0          ; disable (closes any client connections)
```

Protocol 5 only works on the Ethernet interface (I0) and without TLS.

### M586.5: configure the server

| Parameter | Meaning | Default |
|---|---|---|
| `A"list"` | IP addresses and/or subnets allowed to connect, separated by commas, up to 8 entries, e.g. `A"192.168.1.20,10.0.5.0/24"`. `A""` allows any. Connections from other addresses are refused immediately. | any |
| `U<n>` | Only answer requests whose unit id is n (0-255); requests for other unit ids get no reply. `U-1` answers any unit id. | -1 |
| `H<reg>` | Heartbeat holding register, e.g. `H40004` or `H3`. `H-1` turns the heartbeat off. | 40004 |
| `D<ms>` | Heartbeat interval, 10-60000 ms | 500 |
| `W<max>` | Heartbeat counts 0, 1, ... max, then back to 0 | 9999 |
| `E<0/1>` | Default byte order for text in M260.5/M261.5: `E1` = first character in the **low** byte of each register (byte-swapped, as your PLC software expects), `E0` = first character in the high byte (Modbus standard). | 1 |

With no parameters, M586.5 reports the configuration and the statistics: clients connected, requests, exceptions returned, connections refused and connections taken over.

### M260.5: write to the tables

| Parameter | Meaning |
|---|---|
| `R<reg>` | First register, see [addressing](#register-tables-and-addressing) |
| `T<table>` | Table for a 0-based `R` (default 4) |
| `B<v>[:<v>...]` | Values, written to consecutive registers. Registers take -32768 to 65535 (negative values are stored as 16-bit two's complement, i.e. as a PLC INT). Coils and discrete inputs take 0 or 1. Up to 64 values. |
| `D<bit>` | With a single `B0` or `B1`: clear or set only bit 0-15 of the register, leaving the other bits alone |
| `S"text"` | Instead of `B`: ASCII text, two characters per register, up to 128 characters. If the length is odd, the last register's unused byte is 0. |
| `E<0/1>` | Byte order for `S`, overriding M586.5 E |
| `L<n>` | With `S`: write exactly n registers, filling those after the text with 0, so that a shorter serial number doesn't leave old characters behind |

G-code may write all four tables. That is how the Duet sets the discrete inputs and input registers, which the client can only read.

```gcode
M260.5 R40010 B1:0:250            ; 40010 = 1, 40011 = 0, 40012 = 250
M260.5 R40010 B-1                 ; stored as 65535 (0xFFFF), which the PLC reads as INT -1
M260.5 R40050 D3 B1               ; set bit 3 of 40050 (e.g. "pass" flag), other bits unchanged
M260.5 R40050 D3 B0               ; clear it again
M260.5 T0 R12 B1                  ; set coil 12 (00013)
M260.5 R10001 B1                  ; set discrete input 10001
M260.5 R30001 B{floor(heat.heaters[1].current * 10)}   ; publish a value as an input register
M260.5 R40120 S{var.serial} L8    ; serial number from a variable
```

### M261.5: read from the tables

| Parameter | Meaning |
|---|---|
| `R<reg>`, `T<table>` | As for M260.5 |
| `B<n>` | Read n consecutive entries (up to 64). With B the result is always an array. Without B you get a single value. |
| `D<bit>` | Read only bit 0-15 of a register, giving true or false |
| `S<n>` | Read n registers as text, stopping at the first zero byte |
| `E<0/1>` | Byte order for `S`, overriding M586.5 E |
| `V"name"` | Store the result in a new variable instead of displaying it (as for M261.1) |

```gcode
M261.5 R40001 B4                  ; displays e.g. "40001-40004: 0 0 0 1234"
M261.5 R40050 D3 V"passed"        ; var.passed = true/false
M261.5 R40100 V"cmd"              ; var.cmd = command code written by the client
M261.5 R40120 S8 V"serial"        ; var.serial = the text in 40120-40127
```

For a single register you can also use the object model directly, e.g. `if modbus.holdingRegisters[99] == 5`. RRF expressions have no bitwise operators, so use `M261.5 ... D<bit>` to test a bit (or `mod(floor(x / pow(2, bit)), 2)`). To read a register as a signed INT, use `{x > 32767 ? x - 65536 : x}`.

## Object model

Everything is under the top-level key `modbus`:

| Field | Meaning |
|---|---|
| `coils[]`, `discreteInputs[]` | The bit tables, as true/false |
| `inputRegisters[]`, `holdingRegisters[]` | The register tables, as 0-65535 |
| `clients` | Number of clients connected now |
| `requests` | Requests answered since reset |
| `exceptions` | Requests answered with an exception code, e.g. a bad address |
| `idleTime` | Seconds since the last request from any client, or -1 if there hasn't been one since reset |
| `seq` | Goes up by one whenever a client or a G-code changes any value. The heartbeat doesn't count. A plugin can poll this to see whether it needs to re-read the tables. |

Notes for the DWC plugin:
- DWC doesn't fetch `modbus` itself, and it ignores keys it doesn't know, so this key doesn't change DWC's normal traffic. The plugin has to query it.
- Query a table on its own, e.g. `rr_model?key=modbus.holdingRegisters&flags=a0`. If the reply includes `"next":N` with N ≠ 0, ask again with `flags=aN` for the rest. 1024 registers take about two replies.
- When a table is reported as part of a bigger object (e.g. `rr_model?key=modbus` or `M409 K"modbus"`), only its first 16 entries are included, so that the reply can't use up the output buffers.

## Heartbeat

This copies the PLC rung you showed. Every `D` ms (default 500), the Duet adds 1 to the heartbeat holding register (default 40004, i.e. `MBTU_MB_4xx[3]`), wrapping from `W` (default 9999) to 0. It runs whether or not a client is connected, and it doesn't change `modbus.seq`. A client may write the register; counting continues from the new value.

If your PLC's AOI maps `MBTU_MB_4xx[0]` to 40000 instead of 40001, the heartbeat would be at 40003; use `M586.5 H40003`.

## Reacting to the client: triggers and daemon.g

Both of these use standard RRF features with the object model above. No firmware changes are needed.

**Triggers (fast, event-driven).** M581.1 runs `sys/triggerN.g` when an expression becomes true. RRF checks trigger expressions on every pass of its main loop, i.e. within milliseconds.

```gcode
; config.g
M581.1 T2 P"modbus.holdingRegisters[99] != 0" K2 R0   ; client writes a command code to 40100 -> run sys/trigger2.g
M581.1 T3 P"modbus.idleTime > 5" K2 R1                ; while printing, client silent for 5 s -> run sys/trigger3.g
```

```gcode
; sys/trigger2.g - simple command handshake
M261.5 R40100 V"cmd"
if var.cmd == 1
  M98 P"start-cycle.g"
elif var.cmd == 2
  M98 P"home-all.g"
M260.5 R40101 B{var.cmd}       ; acknowledge: echo the command code
M260.5 R40100 B0               ; clear the command so that the trigger can fire again
```

```gcode
; sys/trigger3.g - communication lost
M291 P"Modbus client has stopped polling" S1
M25                            ; pause the job
```

An expression trigger fires when the expression changes from false to true, so the command register must go back to 0 (or the expression false) before the trigger can fire again. Use trigger numbers 2 and up, because 0 and 1 default to emergency stop and pause. `R1` means fire only while printing and `R0` means always.

**daemon.g (polling).** RRF runs `sys/daemon.g` repeatedly. To poll faster than its default, loop inside it:

```gcode
; sys/daemon.g
while true
  if modbus.holdingRegisters[110] == 1 && !global.cycleRunning
    ; ...
  G4 P100                      ; check 10 times a second
```

## Connections

- Up to **2 clients** can be connected at the same time.
- If both connections are in use and a third client connects, the connection that has been idle longest is dropped in its favour, provided that it has been idle for at least 10 seconds. A client that restarts without closing its old connection (crash, cable unplugged) can therefore always reconnect.
- Requests are answered in order. Several requests may be sent without waiting for each response, and a request may be split across TCP segments.
- A frame whose protocol id isn't 0, or whose length field is impossible, closes the connection, as the Modbus TCP specification requires.
- `M122` shows the connection states under "Responder states" (`Modbus(n)`) and a line of Modbus statistics.
- `M111 P2 S1` (debug for module Webserver) logs connections, refusals, takeovers and exceptions to the USB console.

## Supported function codes

| FC | Function | Limits |
|---|---|---|
| 1 | Read Coils | 1-2000 |
| 2 | Read Discrete Inputs | 1-2000 |
| 3 | Read Holding Registers | 1-125 |
| 4 | Read Input Registers | 1-125 |
| 5 | Write Single Coil | value 0xFF00 or 0x0000 |
| 6 | Write Single Register | |
| 15 | Write Multiple Coils | 1-1968 |
| 16 | Write Multiple Registers | 1-123 |
| 22 | Mask Write Register | |
| 23 | Read/Write Multiple Registers | read 1-125, write 1-121; the write is done first |
| 43/14 | Read Device Identification | basic objects: "Duet3D", firmware name, version |

Anything else gets exception 1 (illegal function), including the serial-line-only functions 7, 8, 11, 12 and 17. Out-of-range addresses get exception 2 and bad quantities or lengths get exception 3, as in the specification.

## Building and testing

**Firmware.** The GitHub Actions workflow `.github/workflows/modbus-tcp-build.yml` builds `Duet3Firmware_MB6HC.bin` on every push to `modbus-tcp`, or when you run it from the Actions tab. Download the artifact from the run's Summary page, then upload the `.bin` in DWC (System, Upload System Files) and accept the firmware update. GitHub disables Actions in new forks: enable them once under the fork's Actions tab.

To build locally, follow Duet3D's [Building RepRapFirmware](https://github.com/Duet3D/RepRapFirmware/wiki/Building-RepRapFirmware) instructions and use this branch for RepRapFirmware. The workflow file lists the exact library commits.

**Host tests.** The protocol code (`src/Networking/ModbusTcp/ModbusCore.*`) has no RRF dependencies and is tested on a PC:

```sh
make -C Tools/ModbusTcpTests e2e     # unit tests, then a socket server built from the same code, driven by a Python client
```

**Against the Duet.** The same Python client can test a Duet running this firmware. It overwrites holding registers 900-1023 and coils 200-255:

```sh
python3 Tools/ModbusTcpTests/test_e2e.py --host <duet-ip> --port 502
```

Any Modbus tool works too, e.g. `modpoll -m tcp -t 4 -r 1 -c 10 <duet-ip>` reads 40001-40010. modpoll numbers registers from 1.

## Limitations

- The tables aren't saved: they are zero after every reset or power cycle.
- There is no per-register write protection in the firmware. Any allowed client can write any coil or holding register. Use `M586.5 A` to limit which machines can connect, and keep the Duet on the machine network.
- Modbus TCP has no authentication or encryption. The server isn't available on WiFi or with TLS.
- Table sizes are fixed at build time (`ModbusCore.h`). They use about 2.6 KB of RAM, plus about 1 KB per connection.
- Two lwIP connection slots were added for the server connections (`MEMP_NUM_TCP_PCB` 10 → 12).
- **The MQTT client is removed from this build** (`SUPPORT_MQTT` 0 in `Pins_Duet3_MB6HC.h`) to make room in flash: stock 3.7.1 leaves only about 9 KB of the 1 MB free, and the Modbus server needs about 8.8 KB. `M586 P4`, `M586.4` and `M118 P6` are therefore not available. The CI summary reports the free flash after each build.
