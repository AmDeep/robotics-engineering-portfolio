# MCU and RTOS target examples

These board-specific samples are intentionally separate from the portable host
build:

| Target | Example | Build/runtime status |
| --- | --- | --- |
| AVR ATmega328P | `avr/led_register.c`, direct DDR/PORT bit operations | Register behavior run against host register mocks; not AVR-compiled/flashed |
| ESP32 | `esp32-idf/`, ESP-IDF GPIO plus FreeRTOS delay | Two mocked blink cycles run; official ESP-IDF build/flash not performed |
| STM32 | `stm32-hal/led_task.c`, HAL GPIO toggle | GPIO toggle and 500 ms delay asserted with mock HAL; CubeIDE build not performed |
| PlatformIO native | `platformio/platformio.ini`, native ADC/PWM fixture | Fixture compiled/run with host compiler; PlatformIO package itself not invoked |
| Cortex-M / RISC-V / AArch64 | `arch/armv7m/`, `arch/rv32i/`, `arch/aarch64/` | Cross-assembled with Clang; not emulated or run |
| FreeRTOS / Zephyr | `rtos/freertos/`, `rtos/zephyr/` | Source syntax-checked against mock headers; scheduler behavior simulated separately |
| OpenOCD / GDB | `openocd/stm32f4_stlink.cfg` | Starter SWD configuration and command recipe included; not parsed or run against a board |

For a bare-metal C driver library cross-build when the ARM GNU Embedded
toolchain is installed:

```sh
cmake -S . -B build/arm \
  -DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/arm-none-eabi.cmake \
  -DPORTFOLIO_EMBEDDED_DRIVERS_ONLY=ON
cmake --build build/arm
```

For an Embedded Linux AArch64 build, install a matching cross compiler and
sysroot, then use `cmake/toolchains/aarch64-linux-gnu.cmake` with
`-DCMAKE_SYSROOT=...`. Neither cross compiler nor sysroot was present for this
validation run. The kernel module in `linux/kernel/` also requires headers
matching the target kernel.
