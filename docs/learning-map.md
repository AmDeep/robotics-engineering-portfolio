# Learning map and validation status

The table maps the requested robotics and embedded topics to concrete code.
"Host-tested" means the unit tests exercise the algorithm or driver logic on a
computer. It does not mean the code has been flashed to an MCU or tested on a
physical robot.

| Topic | Portfolio component | Status |
| --- | --- | --- |
| C/C++ fundamentals, pointers, bitwise operations, memory and data structures | C GPIO register model, callbacks, byte ring, fixed-size records; C++ vectors, arrays, maps, queues, RAII | Host-tested |
| Linear algebra, 3D transforms, coordinate frames and rotations | Quaternion composition, inverse, point transform | Host-tested |
| Classical mechanics, dynamics and differential equations | Planar 2R rigid-body inverse dynamics; discrete first-order motor plant used in PID test | Host-tested model; not a multibody simulator |
| Forward/inverse kinematics | Two-link planar arm, reachability checks, elbow branches | Host-tested |
| Jacobians and singularities | Analytic planar Jacobian and determinant | Host-tested |
| Trajectory planning | Quintic rest-to-rest joint trajectory | Host-tested |
| Feedback PID and state-space control | Saturation-bounded PID and discrete two-state `A, B, C, D` model | Host-tested |
| Kalman filters and sensor fusion | Position/velocity filter: inertial acceleration prediction plus wheel-position update | Host-tested on deterministic synthetic trace |
| MCU GPIO, ADC/I²C, timers/PWM, UART/interrupt buffers, SPI/SD block I/O | Seven C/C++ embedded labs in `src/` and `include/portfolio/`; TMP102 I²C callback, thermistor ADC conversion, H-bridge direction and UART baud divisor | Host-tested with register and device fixtures |
| RTOS tasks, scheduling, semaphores/mutexes, latency | Fixed-priority schedule selection, bounded mutex/condition-variable queue, counting semaphore | Host-tested OS primitives; not FreeRTOS or Zephyr |
| Embedded Linux, GPIO interfaces and cross-compilation | Linux GPIO v2 input adapter; read-only kernel module; AArch64 and bare-metal toolchain files | Host fallback compiled; GPIO ioctl and kernel module branches not built; cross compilers/sysroots unavailable |
| ROS 2 communication architecture | `ros2/robot_sensor_bridge` publishes `sensor_msgs/Imu` and `nav_msgs/Odometry` | Source included; ROS 2 not installed here |
| URDF robot modeling | Two-link arm model in the ROS 2 package | Source included; not parsed by `check_urdf` here |
| Gazebo and Isaac Sim | Gazebo world/model starter assets and Isaac scene script | Optional examples; simulator runtimes not installed or validated here |
| Motion planning | Four-connected A* on an occupancy grid | Host-tested |
| SLAM and localization | Encoder differential-drive odometry and scan-based occupancy-grid updates | Mapping/localization building blocks; no loop-closure SLAM claim |
| Computer vision, LiDAR, cameras and IMUs | RGB color-window count, valid-range selection, deterministic IMU data | Host-tested synthetic fixtures; no camera/LiDAR hardware |
| Reinforcement learning | Seeded tabular Q-learning in a five-state navigation task | Host-tested; educational toy environment |
| Simulation-to-real transfer | Validation checklist and hardware acceptance criteria | Documented; physical transfer not performed |
| Hardware integration, debugging, safety and reliability | Bounds checks, CRC, corruption/failure cases, read-only GPIO adapter, hardware notes | Host-tested checks; no safety certification |
| FPGA and HDL | Parameterized PWM counter and testbench | Icarus simulation passed; no FPGA synthesis/board run |
| Embedded security | Ed25519 signature check and dual-slot update model | Host-tested; no target secure element or production key provisioning |
| Automotive standards, wireless stacks, safety certification, PCB fabrication | Not implemented as deployed systems | Future study areas; no compliance, radio, or fabrication claim |

## Suggested progression

1. Change link lengths and target poses, then verify FK/IK round trips.
2. Drive the arm through the quintic trajectory and compare commanded and
   measured joint state in a physics simulator.
3. Replace the synthetic acceleration and wheel observations with timestamped
   sensor logs; tune process and measurement noise from measured residuals.
4. Build the ROS 2 package in a sourced ROS 2 workspace and connect it to
   `robot_state_publisher` and the selected simulator.
5. Cross-compile one embedded driver for a specific MCU, then validate GPIO,
   UART, timer, and ADC behavior on a current-limited bench setup.
6. Add watchdog, brownout, dropped-message, stale-sensor, and emergency-stop
   acceptance tests before operating motors.
