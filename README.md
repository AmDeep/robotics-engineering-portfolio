# Robotics & Embedded Systems Engineering Portfolio

An executable C11/C++20 portfolio for robotics fundamentals and embedded
systems. The repository includes tested kinematics, control, estimation,
planning, perception, and seven firmware-oriented labs. The default build is
dependency-light and runs on a development computer.

**Test scope:** host simulations, mock vendor APIs, source checks, and cross
assembly. No physical robot, MCU, motor, sensor, SD card, ROS 2, Gazebo, or Isaac
Sim installation was connected. Results are simulation values, not hardware
measurements. Native-tool and hardware boundaries are recorded in
[the full checklist audit](docs/full-checklist-audit.md).

## Run it

```sh
make test
make demo
make sim-lab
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
make arch-check          # ARMv7-M, RV32I, and AArch64 assembly with Clang
make hdl-test            # Icarus Verilog + GHDL VHDL simulations
make secure-boot-test    # Ed25519 signing and tamper rejection with OpenSSL
make static-analysis     # Clang static analyzer
make sanitize            # AddressSanitizer and UndefinedBehaviorSanitizer
make target-mocks        # AVR / STM32 / ESP-IDF mocks; FreeRTOS / Zephyr syntax
make pcb-check           # board concept, signal, and load-budget check
make debug-smoke GDB=gdb # host debugger breakpoint, arguments, stack, test run
make coverage GCOV=gcov  # C/C++ line and branch report
```

The optional checks require OpenSSL, Clang, Icarus Verilog (`iverilog`/`vvp`),
GHDL, GDB, and a compiler-matched coverage tool. The CI workflow runs the portable
checks, mocks, debugger smoke, coverage, and sanitizers. Vendor SDKs are not
required by the default build.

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
| Architecture build | ARMv7-M Thumb, RV32I, and AArch64 add routines | Three target objects generated; virtual CPU tests separately check register-width semantics |

The exact floating-point arm, dynamics, odometry, planning, and control outputs
are printed by `make demo`. The sensor-fusion metric is calculated from the
checked-in CSV by `make analyze`; the deterministic generator and analysis
script make the reported value reproducible. The latest host run passed all
13 C++ suites / 425 assertions and 48 Python simulation tests. On the 101-sample trace, wheel-position RMSE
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
- Optional ROS 2 sensor publisher, URDF, Gazebo starter assets, and Isaac Sim
  scene script remain available. Standard-library tests validate the XML and an
  in-process ROS-like graph; actual ROS/Gazebo/Isaac runtimes remain optional.
- Digital/analog circuit calculations, classic CAN and USB setup packet
  parsers, DMA transfer state, dual-slot update/rollback, simulated flash and
  EEPROM wear leveling, a latched safety supervisor, and a wake-aware low-power
  policy.
- Ed25519 version/length/image-signature verification, synthesizable PWM counters
  with passing Verilog and VHDL testbenches, ARMv7-M/RV32I/AArch64 assembly
  objects, and source
  examples for AVR, ESP-IDF, STM32 HAL, FreeRTOS, Zephyr, and a Linux kernel
  diagnostic module. See the audit for exactly what ran and what did not.
- Run `build/portfolio_demo data/fusion_trace.csv --benchmark` after building
  to measure host FK throughput. This number is not an MCU timing or power
  result.

## Virtual target, RTOS, and system simulations

`make sim-lab` runs a software-in-loop scenario with explicit board and sensor
assumptions. It writes JSON, robot-path CSV, and PWM/UART VCD under
`build/sim-results/`; it creates and inspects a tiny root-filesystem archive in a
temporary directory. A deterministic
[reference result](results/reference/full_lab_results.json) is checked in.
See [the run report](docs/simulated-results.md) for assumptions, outcomes,
tests, and coverage.

| Scenario | Result |
| --- | --- |
| STM32F4-style timer/PWM | 20 kHz; 300 high samples in 500 (60%) |
| Motor differential equation | 30.212 rad/s and 1.798 A after 1 s at 35% command |
| Thermistor divider | ADC code 2048/4095; calculated 24.989 °C |
| CAN arbitration | Stop frame ID `0x100` wins over `0x220` |
| CAN-FD timing estimate | 64-byte BRS frame: 422 μs at assumed 500 kbit/s arbitration / 2 Mbit/s data |
| UDS diagnostic subset | ReadDataByIdentifier `F190` returns the 17-byte example VIN; unsupported DID returns a negative response |
| RV32I instruction exercise | 8 instructions execute to EBREAK; ADD/LW/SW return 12, x0 stays zero |
| Two-level cache | Five reads cost 113, 1, 15, 113, 1 cycles with 2 L1 hits and 2 backing-memory accesses |
| Fixed-priority response time | Sensor: 1/5 ticks; logger: 4/10 ticks with 1 tick blocking; both meet assumed deadlines |
| A/B firmware update | Health-check failure rolls back; simulated v2 activates after a valid update |
| RTOS scheduling | Sensor task precedes logger; mutex owner inherits priority 7 |
| Modeled interrupt response | 44 cycles = 0.261905 μs at 168 MHz under stated assumptions |
| ROS-like scan graph | Reliable scan delivered; best-effort queue overflow tested separately |
| Camera/LiDAR/IMU/map | Centroid `(19,12)` px; 8 occupied cells; deterministic IMU fixture |
| A* and domain randomization | 16 waypoints; 50 trials span 0.113409 m in final x |

The virtual-board suite models register maps, ARM/RISC-V register semantics,
an explicitly limited RV32I instruction subset, two-level cache access timing,
memory wait states, GPIO, timers, ADC/DAC, I²C, UART, SPI storage, CAN/CAN-FD,
USB, UDS diagnostic requests, DMA, flash/EEPROM, firmware rollback, low-power
budgets, watchdogs, and faults. Its STM32F4, ESP32-S3, and ATmega328P profiles
are assumptions, not vendor MCU emulators.

`make target-mocks` runs AVR register, STM32 HAL, ESP-IDF blink, and PlatformIO
native fixtures using host mocks; it also syntax-checks FreeRTOS and Zephyr
sources against mock APIs. These catch integration mistakes but are not official
vendor-SDK builds.

The RTOS model tests fixed-priority dispatch, queues, semaphores, mutex priority
inheritance, wait-for cycles, assumed interrupt latency, and classic fixed-priority
response-time bounds with deadline failure cases. The Linux model
tests a character-device contract, module cleanup, filesystem recovery,
loopback retries, Buildroot/Yocto metadata, and a tiny reproducible tar rootfs.
It does not boot a kernel or native Buildroot/Yocto image.

## Debugging, coverage, board design, and examples

- `make debug-smoke GDB=gdb` breaks in host kinematics, prints arguments and a
  stack, then runs the C++ tests. JTAG TAP and SWD request bits are simulated;
  no probe is involved.
- `targets/openocd/stm32f4_stlink.cfg` and its README provide a cautious OpenOCD
  / GDB target recipe. OpenOCD was not installed or run against hardware.
- `make coverage GCOV=gcov` writes first-party C/C++ line and branch summaries
  to `build/coverage/report/project-coverage.md`.
- `make pcb-check` validates the encoder/IMU concept BOM, signals, SVG, and
  assumed regulator budget. The 21.4 mA / 0.0364 W values are calculations, not
  measurements or KiCad ERC/DRC. See the
  [reference board design](hardware/encoder-imu/README.md).
- The MATLAB/Octave differential-drive source and QEMU/Renode exercise notes
  are included. MATLAB/Simulink and native QEMU/Renode were not available here.
  Gazebo-like and Isaac-like settings use the internal Python plant, not those
  simulators.
- The encoder/IMU PCB concept, both RTL implementations, and software
  simulations form a hardware-software co-design exercise. CAN-FD/UDS and
  communication-timeout examples cover automotive messaging without claiming
  standards compliance.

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
