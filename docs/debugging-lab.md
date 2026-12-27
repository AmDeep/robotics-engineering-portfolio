# Debugging, probe, waveform, and fault-injection lab

## Reproducible host debugger

```sh
make debug-smoke GDB=/path/to/gdb
```

The target compiles the host test executable with symbols, breaks at the 2R
forward-kinematics function, prints arguments and a backtrace, then continues
through the tests. This verifies a GDB workflow on the host, not a physical
target or OpenOCD connection.

## OpenOCD target recipe

`targets/openocd/stm32f4_stlink.cfg` shows a typical ST-Link/SWD configuration.
The target-side flow is documented in
[`targets/openocd/README.md`](../targets/openocd/README.md). No probe was
connected and the OpenOCD configuration was not executed here.

## Probe protocol models

`sim.embedded.debug.JTAGTap` models the 16-state IEEE 1149.1 TAP transition
machine. `swd_request` builds a 8-bit SWD request with parity and start/stop
fields; tests inject parity corruption. These protocol checks do not emulate
electrical timing, a probe, target ACK retries, or a real debug port.

## Logic analyzer and scope fixtures

```sh
make sim-lab
```

The scenario writes `build/sim-results/pwm_uart.vcd` and
`build/sim-results/robot_path.csv`. The VCD includes a 20 kHz PWM signal and a
UART start/data/stop frame repeated at 16 samples per bit. It is suitable for
opening in GTKWave or importing into a waveform viewer. Samples are synthesized
from model state; they are not captured from pins or an oscilloscope.

## Faults injected

- UART peer baud mismatch and ring overflow.
- I²C missing-device NACK.
- SPI mode/clock mismatch and short transfer.
- DMA length overruns, flash 0→1 programming, and corrupt EEPROM journal slot.
- Bootloader invalid signature, failed health check, and rollback.
- Watchdog timeout, stale sensor, over-current, and emergency stop.
- Reliable-topic backpressure, network loss/retry exhaustion, and module-init
  rollback.

These are software-in-loop failure cases. They do not substitute for HIL.
