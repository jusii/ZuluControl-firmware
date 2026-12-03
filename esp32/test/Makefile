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

zc_test zc_c3_test: $(SRCS) $(wildcard ../core/*.h) sim.h
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -o $@ $(SRCS)

zc_c3_test: CPPFLAGS += -DCONFIG_IDF_TARGET_ESP32C3=1

c3: zc_c3_test
	./zc_c3_test

real: zc_test
	./zc_test --uf2 ../build/uf2-app.bin --bin ../build/zulucontrol.bin

real-c3: zc_c3_test
	./zc_c3_test --uf2 ../build-esp32c3/uf2-app.bin --bin ../build-esp32c3/zulucontrol.bin

clean:
	rm -f zc_test zc_c3_test

.PHONY: all c3 real real-c3 clean
