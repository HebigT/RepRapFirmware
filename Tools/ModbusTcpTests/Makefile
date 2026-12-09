# Host (PC) tests for the platform-independent Modbus TCP core.
#   make            build and run the unit tests
#   make e2e        also run the end-to-end test: a socket server around the core, driven by a Python Modbus client
# The warning flags match the firmware build closely, so that problems show up here first.

CXX ?= g++
CXXFLAGS := -std=c++20 -O1 -g -Wall -Wextra -Werror -Wshadow -Wundef -Wsign-promo -Wdouble-promotion -Wfloat-conversion -Wnoexcept -I../../src
CORE := ../../src/Networking/ModbusTcp/ModbusCore.cpp ../../src/Networking/ModbusTcp/ModbusCore.h

.PHONY: all test e2e clean
all: test

test_core: test_core.cpp $(CORE)
	$(CXX) $(CXXFLAGS) -o $@ test_core.cpp ../../src/Networking/ModbusTcp/ModbusCore.cpp

host_server: host_server.cpp $(CORE)
	$(CXX) $(CXXFLAGS) -o $@ host_server.cpp ../../src/Networking/ModbusTcp/ModbusCore.cpp

test: test_core
	./test_core

e2e: test host_server
	python3 test_e2e.py ./host_server

clean:
	rm -f test_core host_server
