#include "portfolio/embedded.h"
#include "portfolio/linux_gpio.hpp"
#include "portfolio/robotics.hpp"

#include <cmath>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using namespace portfolio;

namespace {

void write_fusion_trace(const std::string &path) {
  const std::filesystem::path output(path);
  if (output.has_parent_path())
    std::filesystem::create_directories(output.parent_path());
  std::ofstream csv(path);
  if (!csv) throw std::runtime_error("could not open fusion output: " + path);

  csv << "sample,time_s,true_position_m,wheel_position_m,imu_acceleration_m_s2,"
         "fused_position_m,fused_velocity_m_s\n";
  csv << std::fixed << std::setprecision(7);
  constexpr double dt = 0.01;
  double truth_position = 0.0;
  double truth_velocity = 0.0;
  PositionVelocityKalman filter(0.06, 0.025);

  for (int sample = 0; sample <= 100; ++sample) {
    const double time = sample * dt;
    const double truth_acceleration =
        0.20 + 0.025 * std::sin(static_cast<double>(sample) * 0.11);
    if (sample > 0) {
      truth_velocity += truth_acceleration * dt;
      truth_position += truth_velocity * dt;
      filter.predict(truth_acceleration +
                         0.025 * std::sin(static_cast<double>(sample) * 1.37),
                     dt);
    }
    const double wheel_position =
        truth_position +
        0.018 * std::sin(static_cast<double>(sample) * 0.73) +
        0.006 * std::cos(static_cast<double>(sample) * 1.91);
    filter.update_position(wheel_position);
    const PositionVelocity estimate = filter.estimate();
    csv << sample << ',' << time << ',' << truth_position << ','
        << wheel_position << ','
        << truth_acceleration +
               0.025 * std::sin(static_cast<double>(sample) * 1.37)
        << ',' << estimate.position_m << ',' << estimate.velocity_m_s << '\n';
  }
}

void run_optional_gpio(int argc, char **argv) {
  std::string chip;
  std::uint32_t line = 0;
  for (int i = 1; i + 1 < argc; ++i) {
    const std::string arg(argv[i]);
    if (arg == "--gpiochip") chip = argv[++i];
    if (arg == "--line") line = static_cast<std::uint32_t>(std::stoul(argv[++i]));
  }
  if (chip.empty()) return;

  LinuxGpioInput input;
  std::string error;
  bool value = false;
  if (!input.request(chip, line, error) || !input.read(value, error))
    throw std::runtime_error("GPIO input failed: " + error);
  std::cout << "Linux GPIO input: chip=" << chip << " line=" << line
            << " value=" << (value ? 1 : 0) << '\n';
}

void run_host_benchmark() {
  constexpr std::size_t iterations = 1000000U;
  const Arm2R arm;
  double checksum = 0.0;
  const auto start = std::chrono::steady_clock::now();
  for (std::size_t i = 0; i < iterations; ++i) {
    const double q1 = static_cast<double>(i) * 1e-6;
    checksum += arm.forward(q1, 0.35).x;
  }
  const auto stop = std::chrono::steady_clock::now();
  const double elapsed_s =
      std::chrono::duration<double>(stop - start).count();
  std::cout << std::setprecision(8) << "Host FK benchmark: " << iterations
            << " iterations in " << elapsed_s << " s ("
            << iterations / elapsed_s << " evaluations/s), checksum="
            << checksum << '\n';
  std::cout << "This host timing is not an MCU cycle or power measurement.\n";
}

}  // namespace

int main(int argc, char **argv) {
  try {
    const std::string csv_path =
        argc > 1 && std::string(argv[1]).rfind("--", 0) != 0
            ? argv[1]
            : "data/fusion_trace.csv";
    write_fusion_trace(csv_path);

    const Arm2R arm;
    const double q1 = radians(30.0);
    const double q2 = radians(45.0);
    const Vec2 endpoint = arm.forward(q1, q2);
    const auto inverse = arm.inverse(endpoint, false);
    const TrajectorySample midpoint = quintic(0.0, 1.0, 2.0, 1.0);
    const JointTorque gravity_torque =
        inverse_dynamics_2r(ArmDynamics2R{}, {q1, q2}, {0.0, 0.0}, {0.0, 0.0});

    constexpr double radius = 0.05;
    constexpr double wheel_base = 0.30;
    constexpr double ticks_per_revolution = 2048.0;
    const double left_ticks = 0.50 / (2.0 * kPi * radius) * ticks_per_revolution;
    const double right_ticks = 0.60 / (2.0 * kPi * radius) * ticks_per_revolution;
    const Pose2 odometry = integrate_diff_drive(
        {}, left_ticks, right_ticks, radius, wheel_base, ticks_per_revolution);
    const auto path =
        astar_path(8, 7, {{3, 1}, {3, 2}, {3, 3}, {3, 4}, {5, 4}}, {0, 0}, {7, 6});
    const auto obstacle = nearest_obstacle(
        {std::numeric_limits<double>::infinity(), 4.0, 1.25, 8.0, 0.06},
        -0.4, 0.2, 0.12, 10.0);
    const QLearningResult learning = learn_line_maze(2026U);

    gpio_port_t gpio{};
    led_configure_output(&gpio, 5U);
    led_write(&gpio, 5U, true);
    const int32_t temperature_mC = tmp102_register_to_millidegrees(0x1900U);
    const uint32_t arr = pwm_auto_reload(72000000U, 71U, 20000U);
    const uint32_t compare = pwm_compare_from_basis_points(arr, 6000U);

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Robotics and embedded systems simulation results\n";
    std::cout << "2R arm end effector: x=" << endpoint.x << " m, y=" << endpoint.y
              << " m; IK round-trip="
              << (inverse ? "reachable" : "failed") << '\n';
    std::cout << "2R Jacobian determinant at q2=45 deg: "
              << arm.jacobian_determinant(q1, q2) << " m^2\n";
    std::cout << "Gravity-compensation torque: tau1=" << gravity_torque.tau1_nm
              << " N m, tau2=" << gravity_torque.tau2_nm << " N m\n";
    std::cout << "2 s quintic at 1 s: q=" << midpoint.position
              << " rad, qdot=" << midpoint.velocity << " rad/s\n";
    std::cout << "Differential-drive pose: x=" << odometry.x_m
              << " m, y=" << odometry.y_m << " m, yaw="
              << degrees(odometry.yaw_rad) << " deg\n";
    std::cout << "A* path points: " << path.size()
              << "; tabular Q-learning reaches goal: "
              << (learning.learned_path.back() == 4 ? "yes" : "no") << '\n';
    if (obstacle)
      std::cout << "Nearest valid LiDAR return: " << obstacle->range_m
                << " m at " << degrees(obstacle->bearing_rad) << " deg\n";
    std::cout << "TMP102 fixture: " << temperature_mC / 1000.0 << " deg C\n";
    std::cout << "72 MHz timer / PSC=71 / 20 kHz PWM: ARR=" << arr
              << ", 60% compare=" << compare << " of " << arr + 1U << '\n';
    std::cout << "LED output register: 0x" << std::hex << gpio.odr << std::dec
              << "; fusion trace: " << csv_path << '\n';
    run_optional_gpio(argc, argv);
    for (int i = 1; i < argc; ++i)
      if (std::string(argv[i]) == "--benchmark") run_host_benchmark();
    return 0;
  } catch (const std::exception &exception) {
    std::cerr << "portfolio_demo: " << exception.what() << '\n';
    return 1;
  }
}
