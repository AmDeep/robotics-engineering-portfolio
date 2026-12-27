# OpenOCD and GDB example

`stm32f4_stlink.cfg` is a starter configuration for an STM32F4 target and
ST-Link adapter using SWD at 1 MHz. OpenOCD was not installed in this
environment, so the file was not parsed by OpenOCD or connected to a board.
Confirm the exact MCU, adapter wiring, reset circuitry, and OpenOCD version
before using this configuration.

Example session with a previously built ELF:

```sh
openocd -f targets/openocd/stm32f4_stlink.cfg
arm-none-eabi-gdb build/firmware.elf
(gdb) target remote localhost:3333
(gdb) monitor reset halt
(gdb) load
(gdb) break main
(gdb) continue
```

This is a learning recipe, not a claim that target flashing or on-device
debugging was performed. Use a current-limited supply and keep actuators
disconnected during first bring-up.
