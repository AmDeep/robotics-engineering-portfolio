# Robotics & Embedded Systems Engineering Portfolio

An executable C11/C++20 portfolio for robotics fundamentals and embedded
systems. The repository includes tested kinematics, control, estimation,
planning, perception, and seven firmware-oriented labs. The default build is
dependency-light and runs on a development computer.

**Test scope:** host simulations and unit tests. No physical robot, MCU, motor,
sensor, SD card, ROS 2 installation, Gazebo installation, or Isaac Sim
installation was connected for these results. The included numbers are
reproducible simulation or register-fixture outputs, not hardware measurements.
The per-topic run status is recorded in
[the full checklist audit](docs/full-checklist-audit.md).

## Run it

```sh
make test
make demo
python3 scripts/analyze_fusion.py data/fusion_trace.csv --assert
```

The demo creates `data/fusion_trace.csv` with 101 deterministic samples at
100 Hz. The C++ test executable exercises the robotics and embedded APIs; the
Python analysis reports wheel-only and fused position error from that trace.
An equivalent CMake build is available:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
./build/portfolio_demo data/fusion_trace.csv
```

Additional locally exercised checks:

```sh
make arch-check          # ARMv7-M and RV32I assembly cross-assembly with Clang
make hdl-test            # Icarus Verilog simulation
make secure-boot-test    # Ed25519 signing and tamper rejection with OpenSSL
make static-analysis     # Clang static analyzer
make sanitize            # AddressSanitizer and UndefinedBehaviorSanitizer
```

The optional checks require OpenSSL, Clang, and Icarus Verilog (`iverilog`/`vvp`).
They run in the repository workflow. Vendor SDK and hardware examples are
separate and have their own status in the audit.

## Results from the included simulation

| Experiment | Configuration | Result |
| --- | --- | --- |
| 2-link arm FK/IK | 0.35 m + 0.25 m links; q = 30°, 45° | Forward and inverse kinematics return the same reachable point |
| Jacobian | Same arm; q₂ = 45° | Nonzero determinant; at q₂ = 0°, determinant is zero |
| Arm gravity compensation | 1.2 kg + 0.8 kg links, gravity 9.80665 m/s² | Joint torques calculated from the planar 2R dynamics model |
| Trajectory | 0 → 1 rad in 2 s, quintic time scaling | At 1 s: 0.5 rad and 0.9375 rad/s |
| Differential-drive odometry | 50 mm wheels, 300 mm track, 2048 ticks/rev; 0.50 m / 0.60 m wheel travel | Curved pose and 0.3333 rad heading change |
| Timer/PWM | 72 MHz timer, prescaler 71, 20 kHz, 60% command | ARR = 49; compare = 30 of 50 counts |
| TMP102 conversion | Register fixtures `0x1900`, `0xF600` | +25.000 °C, −10.000 °C |
| UART CRC | CRC-16/CCITT-FALSE, check string `123456789` | `0x29B1` |
| Electronics models | 10 kΩ / 10 kΩ divider at 3.3 V; 1 kΩ / 100 nF RC | 1.65 V midpoint; 1591.549 Hz cutoff |
| 12-bit DAC model | 1.65 V reference input 3.3 V | Code 2048 / 4095 |
| Ed25519 firmware check | Ephemeral key; signature covers version, length, and image | Valid signature accepted; altered image and version rejected |
| PWM RTL simulation | 50-cycle period, 0%, 60%, 100%, 120% commands | 0, 30, 50, 50 high cycles |
| Architecture build | ARMv7-M Thumb and RV32I add routines | Both target object files generated; not run on a CPU/emulator |

The exact floating-point arm, dynamics, odometry, planning, and control outputs
are printed by `make demo`. The sensor-fusion metric is calculated from the
checked-in CSV by `make analyze`; the deterministic generator and analysis
script make the reported value reproducible. The latest host run passed all
12 test suites and 422 assertions. On the 101-sample trace, wheel-position RMSE
was 0.01335357 m and fused-position RMSE was 0.00389875 m, a 70.80% reduction
for this seeded simulation.

## The seven embedded labs

| Lab | Implemented behavior | Host verification |
| --- | --- | --- |
| LED / GPIO | Register-style mode/output masks; pin bounds checked | Configure pin 5, set high, toggle low |
| Digital thermometer | TMP102 I²C register read adapter and signed conversion; 10 kΩ/B3950 thermistor ADC conversion | `0x1900` = 25 °C; 10-bit code 512/1024 at 3.3 V = 25 °C; failed I²C and ADC saturation rejected |
| PWM motor command | Timer prescaler/ARR, basis-point duty mapping, signed H-bridge direction mapping | 72 MHz → 1 MHz counter; 20 kHz ARR 49; 60% compare 30; out-of-range commands rejected |
| UART link | 48 MHz baud-divisor calculation, 64-byte single-producer/single-consumer ring, overflow count, CRC-16 | 115200 baud request → divisor 417 / 115107 baud; FIFO and CRC check vector `0x29B1` |
| SD-style data logger | Fixed 512-byte block record, little-endian fields, CRC, injected block-write interface | Memory-card sector mock, readback, corruption and write-failure cases |
| Real-time monitoring | Fixed-priority ready-task selector and bounded producer/consumer queue | Schedule selection and 500 ordered threaded samples |
| Embedded Linux GPIO | Optional read-only Linux GPIO character-device v2 input | Fallback host build passed; kernel GPIO headers were unavailable, so the ioctl branch was not compiled or run |

The sector logger demonstrates deterministic record layout and SD-sector
I/O boundaries; it does **not** claim to implement FAT. The demonstration CSV
uses the host filesystem, while an MCU SD-card deployment should put the block
adapter below a maintained filesystem such as FatFs or littlefs. The UART ring
uses compiler signal fences for a single-core ISR/foreground pattern; adapt
barriers and atomicity to the target MCU and DMA/SMP architecture.

## Robotics modules

- 3D quaternion rotations and composable rigid transforms.
- Planar two-joint forward/inverse kinematics, 2×2 Jacobian, and singularity
  detection.
- Planar 2R inverse dynamics with inertia, Coriolis/centrifugal, and gravity
  terms.
- Quintic rest-to-rest trajectory, bounded PID, discrete state-space step, and
  a position/velocity Kalman filter that fuses inertial acceleration with
  wheel-position observations.
- Differential-drive encoder odometry, grid A* path planning, range-scan
  filtering, 2D occupancy-grid ray updates, RGB thresholding, and a seeded
  tabular Q-learning line-maze example.
- Optional ROS 2 sensor publisher, URDF model, Gazebo starter assets, and an
  Isaac Sim scene script are kept outside the host build; their runtime
  dependencies are not part of the verified test run.
- Digital/analog circuit calculations, classic CAN and USB setup packet
  parsers, DMA transfer state, dual-slot update/rollback, simulated flash and
  EEPROM wear leveling, a latched safety supervisor, and a wake-aware low-power
  policy.
- Ed25519 version/length/image-signature verification, a synthesizable PWM counter with a
  passing Verilog testbench, ARMv7-M/RV32I assembly objects, and source
  examples for AVR, ESP-IDF, STM32 HAL, FreeRTOS, Zephyr, and a Linux kernel
  diagnostic module. See the audit for exactly what ran and what did not.
- Run `build/portfolio_demo data/fusion_trace.csv --benchmark` after building
  to measure host FK throughput. This number is not an MCU timing or power
  result.

See [the learning map](docs/learning-map.md) for coverage and validation
boundaries, and [hardware validation notes](docs/hardware-validation.md)
before connecting any circuit or actuator.

## Related open hardware

The companion [robotics encoder and IMU hub](https://github.com/AmDeep/impactful-pcb-projects/tree/main/designs/robotics-encoder-imu-hub)
provides a separate low-voltage sensor-interface PCB design. It is not a motor
driver and should not carry motor current.

## License

Original source code and documentation in this repository are licensed under
the MIT License. Third-party tools and hardware datasheets retain their own
licenses and terms.
