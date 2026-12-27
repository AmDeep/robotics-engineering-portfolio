# Learning map and validation status

The table maps each requested topic to runnable host code, tests, or an explicit
example. "Simulated" means an assumed software plant/protocol was exercised; it
does not mean the code ran on an MCU, radio, kernel, or physical robot.

| Topic | Portfolio component | Status |
| --- | --- | --- |
| C/C++ fundamentals, pointers, bitwise operations, memory and data structures | C GPIO register model, callbacks, byte ring, fixed-size records; C++ vectors, maps, queues, RAII | Host-tested; 13 suites / 425 assertions |
| MISRA-oriented embedded discipline | Clang analyzer, strict warning flags, bounded memory/API checks | Custom subset checked; not MISRA certification |
| Linear algebra, 3D transforms, coordinate frames and rotations | Quaternion composition, inverse, point transform | Host-tested |
| Classical mechanics, dynamics and differential equations | Planar 2R inverse dynamics; DC-motor electrical/mechanical ODE and differential-drive plant | Host-tested model; not a multibody/contact simulator |
| Forward/inverse kinematics | Two-link planar arm, reachability checks, elbow branches | Host-tested |
| Jacobians and singularities | Analytic planar Jacobian and determinant | Host-tested |
| Trajectory planning | Quintic rest-to-rest joint trajectory | Host-tested |
| Feedback PID and state-space control | Saturation-bounded PID and discrete two-state `A, B, C, D` model | Host-tested |
| Kalman filters and sensor fusion | Position/velocity filter: inertial acceleration prediction plus wheel-position update | Host-tested on deterministic synthetic trace |
| MCU, GPIO, ADC/DAC, timer/PWM, UART/I²C/SPI, CAN/USB/DMA | Seven C/C++ labs plus Python virtual boards for STM32F4/ESP32-S3/ATmega328P | Host tests and platform API mocks pass; no official SDK or physical board |
| Sensor/actuator integration | TMP102, ADC thermistor, encoder, IMU, camera, LiDAR, PWM motor and safety interfaces | Deterministic scenario and fault injection pass; no sensor or motor connected |
| RTOS tasks, scheduling, semaphores/mutexes, latency | Fixed-priority scheduler, bounded queue, semaphores, priority inheritance, deadlock detector | Host-tested model; FreeRTOS/Zephyr source compiles against mocks, not official kernels |
| Embedded Linux, GPIO, filesystems, network and cross-compilation | Virtual char device/module lifecycle, atomic file recovery, reliable loopback, rootfs package, AArch64 assembly | Software model tested; kernel not booted, Buildroot/Yocto not run |
| ROS 2 communication architecture | `ros2/robot_sensor_bridge` plus in-process topic graph with QoS depth/reliability behavior | XML/source validation and QoS simulation pass; ROS middleware not installed |
| URDF robot modeling | Two-link arm model in the ROS 2 package | XML parse and link/joint-reference tests pass; no `check_urdf` runtime |
| Gazebo and Isaac Sim | Starter assets plus two explicitly named fixed-step internal plant profiles | Python equivalent runs; Gazebo and Isaac Sim themselves not run |
| Motion planning | Four-connected A* on an occupancy grid | Host-tested |
| SLAM and localization | Encoder odometry, gyro/encoder yaw fusion, synthetic LiDAR occupancy updates, A* | Host-tested mapping/localization building blocks; no loop-closure SLAM claim |
| Computer vision, LiDAR, cameras and IMUs | RGB threshold, synthetic camera centroid, range scan, seeded IMU, fusion | Host-tested deterministic synthetic fixtures; no physical perception sensors |
| Reinforcement learning | Seeded tabular Q-learning in a five-state navigation task | Host-tested; educational toy environment |
| Simulation-to-real transfer | 50 seeded friction/speed variants, target-mock interfaces, hardware acceptance matrix | Parameter sensitivity shown; no physical transfer performed |
| Hardware integration, debugging, safety and reliability | Bounds/fault cases, mock HAL, GDB host smoke, JTAG/SWD model, VCD traces and safety case | Host/mock checks pass; no probe/oscilloscope or safety certification |
| FPGA and HDL | Parameterized PWM counter and testbench | Icarus simulation passed; no FPGA synthesis/board run |
| Embedded security | Ed25519 signature check and dual-slot update model | Host-tested; no target secure element or production key provisioning |
| Wireless protocols | BLE advertising/MTU fragmentation and Wi-Fi retry/loss model | Host-tested protocol assumptions; no radio or RF test |
| Automotive safety fundamentals | E-stop, overcurrent, thermal/stale sensor, watchdog fault matrix | Educational safety model only; no standard assessment or certification |
| PCB design and prototyping | Encoder/IMU BOM, netlist, placement SVG, current/thermal assumptions | Structural and load-budget checks pass; no KiCad ERC/DRC, fab, or bring-up |
| MATLAB/Simulink, QEMU/Renode, CubeIDE, PlatformIO, KiCad | MATLAB reference, emulator workflow, PlatformIO native sample, MCU mock integrations | Host alternatives run; named vendor tools remain unverified |

## Physical follow-up sequence

1. Change link lengths and target poses, then verify FK/IK round trips.
2. Compare the Python plant with Gazebo/Isaac using the same recorded command
   trace and document model mismatch.
3. Replace generated sensor fixtures with timestamped board logs; re-estimate
   noise/covariance from measured residuals.
4. Build the ROS 2 package in a sourced ROS 2 workspace and connect it to
   `robot_state_publisher` and a selected simulator.
5. Run official MCU/RTOS SDK builds, then validate GPIO, UART, timer, ADC, and
   sensor wiring on a current-limited bench.
6. Run probe, HIL, electrical/PCB, thermal, power, radio, and safety acceptance
   checks before any robot carries a load or operates near people.
