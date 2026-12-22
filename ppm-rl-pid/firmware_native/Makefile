# Native-host build of the REAL firmware control core against Arduino shims.
# Compiles ../../firmware/balancing_robot/src/control/pid_controller.cpp
# UNMODIFIED (never writes under firmware/).
#
#   make test    build and run test_core
#   make all     build only
#   make clean

ROOT     := $(patsubst %/,%,$(dir $(abspath $(lastword $(MAKEFILE_LIST)))))
FW_SRC   := $(abspath $(ROOT)/../../firmware/balancing_robot/src)
BUILD    := $(ROOT)/build

CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -g -Wall -Wextra -Wno-unused-parameter
CPPFLAGS += -I$(ROOT)/shims -I$(FW_SRC)/control -I$(FW_SRC)/config -I$(FW_SRC)/sensors
DEPFLAGS := -MMD -MP

REAL_SRC := $(FW_SRC)/control/pid_controller.cpp
TEST_SRC := $(ROOT)/test_core.cpp
BIN      := $(BUILD)/test_core
OBJS     := $(BUILD)/pid_controller.o $(BUILD)/test_core.o
DEPS     := $(OBJS:.o=.d)

.PHONY: all test clean
all: $(BIN)

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/pid_controller.o: $(REAL_SRC) | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(DEPFLAGS) -c $< -o $@

$(BUILD)/test_core.o: $(TEST_SRC) | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(DEPFLAGS) -c $< -o $@

$(BIN): $(OBJS)
	$(CXX) $(OBJS) -o $@ $(LDFLAGS)

test: $(BIN)
	$(BIN)

clean:
	rm -rf $(BUILD)

-include $(DEPS)
