#!/usr/bin/env sh
set -eu

mkdir -p build/target-mocks
cc -std=c11 -Wall -Wextra -Wpedantic \
  -Itests/target_mocks tests/target_mocks/avr_register_test.c \
  -o build/target-mocks/avr-register-test
cc -std=c11 -Wall -Wextra -Wpedantic \
  -Itests/target_mocks/stm32 tests/target_mocks/stm32_hal_test.c \
  -o build/target-mocks/stm32-hal-test
cc -std=c11 -Wall -Wextra -Wpedantic -DPORTFOLIO_HOST_TEST \
  -Itests/target_mocks/esp32 tests/target_mocks/esp32_mock_test.c \
  -o build/target-mocks/esp32-idf-test
build/target-mocks/avr-register-test
build/target-mocks/stm32-hal-test
build/target-mocks/esp32-idf-test
${CXX:-c++} -std=c++20 -Wall -Wextra -Wpedantic \
  targets/platformio/src/main.cpp -o build/target-mocks/platformio-native
build/target-mocks/platformio-native
cc -std=c11 -Wall -Wextra -Wpedantic \
  -Itests/target_mocks/freertos -fsyntax-only rtos/freertos/monitor_tasks.c
cc -std=c11 -Wall -Wextra -Wpedantic \
  -Itests/target_mocks/zephyr -fsyntax-only rtos/zephyr/src/main.c
printf '%s\n' "AVR, STM32 HAL, ESP-IDF, PlatformIO-native runs and FreeRTOS/Zephyr API syntax checks passed."
