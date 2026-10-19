# Host tests for the ESP32 port: the slave link, the firmware stream, and
# the controller against the ported ZuluSCSI master.
#
#   make                 build and run
#   make real            also check the build's UF2 (idf.py build uf2-app first)

CXX ?= g++
CXXFLAGS = -std=c++17 -Wall -Wextra -Wno-unused-parameter -g -O1 -pthread -I ../core -I ../../src
SRCS = test_main.cpp sim.cpp ../core/zc_link.cpp ../core/zc_controller.cpp ../core/zc_fwimage.cpp ../../src/url_decode.cpp

all: zc_test
	./zc_test

zc_test: $(SRCS) $(wildcard ../core/*.h) sim.h
	$(CXX) $(CXXFLAGS) -o $@ $(SRCS)

real: zc_test
	./zc_test --uf2 ../build/uf2-app.bin --bin ../build/zulucontrol.bin

clean:
	rm -f zc_test

.PHONY: all real clean
