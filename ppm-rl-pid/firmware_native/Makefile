# Native-host build of the REAL firmware control core against Arduino shims.
# Compiles ../../firmware/balancing_robot/src/control/{pid_controller,nn_gain}.cpp
# UNMODIFIED (never writes under firmware/).
#
#   make test    build + run test_core and test_nn
#   make all     build only
#   make clean

ROOT     := $(patsubst %/,%,$(dir $(abspath $(lastword $(MAKEFILE_LIST)))))
FW_SRC   := $(abspath $(ROOT)/../../firmware/balancing_robot/src)
BUILD    := $(ROOT)/build

CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -g -Wall -Wextra -Wno-unused-parameter
CPPFLAGS += -I$(ROOT)/shims -I$(FW_SRC)/control -I$(FW_SRC)/config -I$(FW_SRC)/sensors
DEPFLAGS := -MMD -MP

REAL_PID := $(FW_SRC)/control/pid_controller.cpp
REAL_NN  := $(FW_SRC)/control/nn_gain.cpp
BIN      := $(BUILD)/test_core
NN_BIN   := $(BUILD)/test_nn
OBJS     := $(BUILD)/pid_controller.o $(BUILD)/nn_gain.o $(BUILD)/test_core.o
NN_OBJS  := $(BUILD)/pid_controller.o $(BUILD)/nn_gain.o $(BUILD)/test_nn.o
DEPS     := $(OBJS:.o=.d) $(NN_OBJS:.o=.d)

.PHONY: all test clean
all: $(BIN) $(NN_BIN)

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/pid_controller.o: $(REAL_PID) | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(DEPFLAGS) -c $< -o $@

$(BUILD)/nn_gain.o: $(REAL_NN) $(FW_SRC)/control/nn_gain_weights.h | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(DEPFLAGS) -c $< -o $@

$(BUILD)/test_core.o: $(ROOT)/test_core.cpp | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(DEPFLAGS) -c $< -o $@

$(BUILD)/test_nn.o: $(ROOT)/test_nn.cpp | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(DEPFLAGS) -c $< -o $@

$(BIN): $(OBJS)
	$(CXX) $(OBJS) -o $@ $(LDFLAGS)

$(NN_BIN): $(NN_OBJS)
	$(CXX) $(NN_OBJS) -o $@ $(LDFLAGS)

test: $(BIN) $(NN_BIN)
	$(BIN)
	$(NN_BIN)

clean:
	rm -rf $(BUILD)

-include $(DEPS)
