CC ?= cc
CXX ?= c++
CFLAGS ?= -O2 -std=c11 -Wall -Wextra -Wpedantic
CXXFLAGS ?= -O2 -std=c++20 -Wall -Wextra -Wpedantic
BUILD := build
INCLUDES := -Iinclude
CORE := $(BUILD)/robotics.o $(BUILD)/electronics.o $(BUILD)/firmware.o \
	$(BUILD)/protocols.o $(BUILD)/embedded.o $(BUILD)/linux_gpio.o

.PHONY: all test demo analyze arch-check hdl-test secure-boot-test \
	static-analysis sanitize clean

all: $(BUILD)/portfolio_tests $(BUILD)/portfolio_demo

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/robotics.o: src/robotics.cpp include/portfolio/robotics.hpp | $(BUILD)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

$(BUILD)/electronics.o: src/electronics.cpp include/portfolio/electronics.hpp | $(BUILD)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

$(BUILD)/firmware.o: src/firmware.cpp include/portfolio/firmware.hpp | $(BUILD)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

$(BUILD)/protocols.o: src/protocols.cpp include/portfolio/protocols.hpp | $(BUILD)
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

arch-check:
	sh scripts/compile_arch_examples.sh

hdl-test:
	sh scripts/run_hdl_tests.sh

secure-boot-test:
	python3 scripts/secure_boot_demo.py

static-analysis:
	clang --analyze -o /dev/null -Wno-unused-command-line-argument \
		-std=c11 -Iinclude src/embedded.c
	for source in src/robotics.cpp src/electronics.cpp src/firmware.cpp \
		src/protocols.cpp src/linux_gpio.cpp apps/portfolio_demo.cpp \
		tests/test_main.cpp; do \
		clang++ --analyze -o /dev/null -Wno-unused-command-line-argument \
			-std=c++20 -Iinclude "$$source" || exit $$?; \
	done

sanitize:
	$(MAKE) BUILD=build/sanitize \
		CFLAGS='-O1 -g -std=c11 -Wall -Wextra -Wpedantic -fsanitize=address,undefined' \
		CXXFLAGS='-O1 -g -std=c++20 -Wall -Wextra -Wpedantic -fsanitize=address,undefined' test

clean:
	rm -rf build
