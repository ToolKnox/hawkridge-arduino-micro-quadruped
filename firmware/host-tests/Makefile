# Host unit tests for the Hawkridge Micro Quadruped firmware logic (no hardware needed).
# Run from the repository root: make -C firmware/host-tests
CXX ?= g++
CXXFLAGS ?= -std=c++11 -O1 -Wall -Wextra -Werror -I../micro_quadruped
BUILD ?= ./build

all: test

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/test_quad_core: test_quad_core.cpp ../micro_quadruped/quad_core.h ../micro_quadruped/quad_config.h | $(BUILD)
	$(CXX) $(CXXFLAGS) $< -o $@ -lm

test: $(BUILD)/test_quad_core
	$(BUILD)/test_quad_core

clean:
	rm -rf $(BUILD)

.PHONY: all test clean
