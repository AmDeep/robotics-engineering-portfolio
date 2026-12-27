CC ?= cc
CXX ?= c++
CFLAGS ?= -O2 -std=c11 -Wall -Wextra -Wpedantic
CXXFLAGS ?= -O2 -std=c++20 -Wall -Wextra -Wpedantic
BUILD := build
INCLUDES := -Iinclude
CORE := $(BUILD)/robotics.o $(BUILD)/embedded.o $(BUILD)/linux_gpio.o

.PHONY: all test demo analyze clean

all: $(BUILD)/portfolio_tests $(BUILD)/portfolio_demo

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/robotics.o: src/robotics.cpp include/portfolio/robotics.hpp | $(BUILD)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

$(BUILD)/embedded.o: src/embedded.c include/portfolio/embedded.h | $(BUILD)
	$(CC) $(CFLAGS) $(INCLUDES) -c $< -o $@

$(BUILD)/linux_gpio.o: src/linux_gpio.cpp include/portfolio/linux_gpio.hpp | $(BUILD)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

$(BUILD)/portfolio_tests: tests/test_main.cpp $(CORE) include/portfolio/rtos.hpp | $(BUILD)
	$(CXX) $(CXXFLAGS) $(INCLUDES) $< $(CORE) -pthread -o $@

$(BUILD)/portfolio_demo: apps/portfolio_demo.cpp $(CORE) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(INCLUDES) $< $(CORE) -o $@

test: all
	$(BUILD)/portfolio_tests
	$(BUILD)/portfolio_demo data/fusion_trace.csv
	python3 scripts/analyze_fusion.py data/fusion_trace.csv --assert

demo: all
	$(BUILD)/portfolio_demo data/fusion_trace.csv

analyze:
	python3 scripts/analyze_fusion.py data/fusion_trace.csv --assert

clean:
	rm -rf $(BUILD)
