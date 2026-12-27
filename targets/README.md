# MCU and RTOS target examples

These board-specific samples are intentionally separate from the portable host
build:

| Target | Example | Build/runtime status |
| --- | --- | --- |
| AVR ATmega328P | `avr/led_register.c`, direct DDR/PORT bit operations | Source only; AVR compiler and board unavailable |
| ESP32 | `esp32-idf/`, ESP-IDF GPIO plus FreeRTOS delay | Source only; ESP-IDF and board unavailable |
| STM32 | `stm32-hal/led_task.c`, HAL GPIO toggle | Source only; CubeIDE project and board unavailable |
| Cortex-M / RISC-V | `arch/armv7m/add.S`, `arch/rv32i/add.S` | Cross-assembled with Clang; not emulated or run |
| FreeRTOS / Zephyr | `rtos/freertos/`, `rtos/zephyr/` | Integration examples; RTOS SDKs unavailable |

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
