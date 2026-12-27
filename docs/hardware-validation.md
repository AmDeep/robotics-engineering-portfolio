# Hardware validation and safety boundary

All checked-in measurements are simulation or fixture values. No claim of
physical-device testing is made. The Linux GPIO adapter requests an **input**
line only. It does not configure outputs or drive an actuator.

## Before using the examples on hardware

1. Select a board and record its logic voltage, pin map, clock tree, timer
   clock, interrupt priorities, and compiler version.
2. Check the exact sensor datasheet and board wiring before applying power.
   The TMP102 example assumes the 12-bit temperature register format and a
   signed 0.0625 °C/LSB conversion.
3. Use a current-limited supply. Keep MCU/sensor ground references correct.
   Do not connect a motor directly to a GPIO pin or this repository's
   low-voltage encoder/IMU carrier.
4. Verify motor driver voltage/current ratings, flyback path, thermal limits,
   braking behavior, and emergency stop independently. Start with the motor
   disconnected and test the PWM waveform on a scope or logic analyzer.
5. Measure UART baud error and bus timing on the target. `volatile` fields and
   compiler signal fences in the ring-buffer example are not a substitute for
   target-specific interrupt, DMA, cache-coherency, or multicore guarantees.
6. For SD logging, verify card initialization, sector alignment, filesystem
   recovery, power-loss behavior, wear, and write latency. The included record
   codec is not a filesystem.
7. Run watchdog, timeout, sensor-disconnect, out-of-range, stalled-motor, and
   lost-communications tests before enabling motion.

## Acceptance measurements to record

| Subsystem | Measure on target | Example acceptance evidence |
| --- | --- | --- |
| GPIO/LED | Pin voltage, rise/fall time, correct reset state | Logic-analyzer capture and board/pin reference |
| Thermometer | Sensor reading against calibrated reference | Temperature, ambient conditions, sensor part/revision |
| PWM motor | Frequency, duty, current, temperature, stop response | Scope capture plus current-limited load test |
| UART | Baud error, framing errors, overflow/drop count | Long-run packet count and CRC error count |
| SD logger | Sustained write rate and power-loss recovery | Dataset size, card model, filesystem, recovery test |
| RTOS monitor | Worst-case execution and response time | Scheduler configuration, load, deadline misses |
| Linux GPIO | Kernel, GPIO chip/line mapping, permission model | Board model and read-only line test record |

These examples are educational and are not certified for medical, automotive,
industrial safety, or life-critical operation.
