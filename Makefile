CC ?= cc
CXX ?= c++
GCOV ?= gcov
GDB ?= gdb
CFLAGS ?= -O2 -std=c11 -Wall -Wextra -Wpedantic
CXXFLAGS ?= -O2 -std=c++20 -Wall -Wextra -Wpedantic
BUILD := build
INCLUDES := -Iinclude
CORE := $(BUILD)/robotics.o $(BUILD)/electronics.o $(BUILD)/firmware.o \
	$(BUILD)/protocols.o $(BUILD)/embedded.o $(BUILD)/linux_gpio.o

.PHONY: all test demo analyze arch-check hdl-test secure-boot-test \
	static-analysis sanitize clean sim-test sim-lab embedded-lint coverage debug-smoke target-mocks pcb-check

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
	$(MAKE) sim-test
	$(MAKE) embedded-lint
	$(MAKE) target-mocks
	$(MAKE) pcb-check
	python3 sim/run_full_lab.py --output $(BUILD)/sim-results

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

sim-test:
	python3 -m unittest discover -s sim/tests -t .

sim-lab:
	python3 sim/run_full_lab.py --output $(BUILD)/sim-results

embedded-lint:
	python3 scripts/check_embedded_subset.py

target-mocks:
	sh scripts/run_target_mocks.sh

pcb-check:
	python3 scripts/check_pcb_concept.py

sanitize:
	$(MAKE) BUILD=build/sanitize \
		CFLAGS='-O1 -g -std=c11 -Wall -Wextra -Wpedantic -fsanitize=address,undefined' \
		CXXFLAGS='-O1 -g -std=c++20 -Wall -Wextra -Wpedantic -fsanitize=address,undefined' test

coverage:
	rm -rf build/coverage
	$(MAKE) BUILD=build/coverage \
		CFLAGS='-O0 -g -std=c11 -Wall -Wextra -Wpedantic --coverage' \
		CXXFLAGS='-O0 -g -std=c++20 -Wall -Wextra -Wpedantic --coverage' test
	mkdir -p build/coverage/report
	rm -f ./*.gcov
	$(GCOV) -b -c -o build/coverage/embedded.gcno src/embedded.c > build/coverage/report/gcov-summary.txt
	for source in src/robotics.cpp src/electronics.cpp src/firmware.cpp \
		src/protocols.cpp src/linux_gpio.cpp; do \
		base=$$(basename "$$source" .cpp); \
		$(GCOV) -b -c -o "build/coverage/$$base.gcno" "$$source" \
			>> build/coverage/report/gcov-summary.txt || exit $$?; \
	done
	$(GCOV) -b -c -o build/coverage/portfolio_tests-test_main.gcno \
		tests/test_main.cpp >> build/coverage/report/gcov-summary.txt
	$(GCOV) -b -c -o build/coverage/portfolio_demo-portfolio_demo.gcno \
		apps/portfolio_demo.cpp >> build/coverage/report/gcov-summary.txt
	mv ./*.gcov build/coverage/report/
	python3 scripts/summarize_coverage.py build/coverage/report/gcov-summary.txt \
		> build/coverage/report/project-coverage.md
	cat build/coverage/report/project-coverage.md

debug-smoke:
	$(CC) -g -O0 -std=c11 -Wall -Wextra -Wpedantic $(INCLUDES) \
		-c src/embedded.c -o $(BUILD)/debug-embedded.o
	$(CXX) -g -O0 -std=c++20 -Wall -Wextra -Wpedantic $(INCLUDES) \
		tests/test_main.cpp src/robotics.cpp src/electronics.cpp \
		src/firmware.cpp src/protocols.cpp src/linux_gpio.cpp \
		$(BUILD)/debug-embedded.o \
		-pthread -o $(BUILD)/portfolio_debug_tests
	$(GDB) --batch -ex 'break portfolio::Arm2R::forward(double, double) const' \
		-ex run -ex 'info args' -ex 'bt' -ex 'disable 1' -ex continue \
		--args $(BUILD)/portfolio_debug_tests

clean:
	rm -rf build
