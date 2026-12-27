#include "portfolio/embedded.h"
#include "portfolio/linux_gpio.hpp"
#include "portfolio/robotics.hpp"
#include "portfolio/rtos.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace portfolio;

namespace {
int assertions = 0;

void expect(bool condition, const std::string &message) {
  ++assertions;
  if (!condition) throw std::runtime_error(message);
}

void near(double actual, double expected, double tolerance,
          const std::string &message) {
  expect(std::abs(actual - expected) <= tolerance,
         message + " (actual=" + std::to_string(actual) +
             ", expected=" + std::to_string(expected) + ")");
}

void test_coordinate_frames() {
  const Transform3 base_to_world{Quaternion::from_yaw(radians(90.0)),
                                 {1.0, 2.0, 0.0}};
  const Vec3 point = base_to_world.apply({1.0, 0.0, 0.0});
  near(point.x, 1.0, 1e-12, "yaw transform x");
  near(point.y, 3.0, 1e-12, "yaw transform y");
  const Vec3 round_trip = base_to_world.inverse().apply(point);
  near(round_trip.x, 1.0, 1e-12, "inverse transform x");
  near(round_trip.y, 0.0, 1e-12, "inverse transform y");
}

void test_planar_kinematics() {
  const Arm2R arm;
  const Vec2 target = arm.forward(radians(30.0), radians(45.0));
  const auto solution = arm.inverse(target, false);
  expect(solution.has_value(), "reachable arm pose has an IK solution");
  near(arm.forward((*solution)[0], (*solution)[1]).x, target.x, 1e-10,
       "IK returns target x");
  near(arm.forward((*solution)[0], (*solution)[1]).y, target.y, 1e-10,
       "IK returns target y");
  expect(!arm.inverse({1.0, 1.0}, false).has_value(),
         "unreachable arm target is rejected");
  near(arm.jacobian_determinant(0.4, 0.0), 0.0, 1e-12,
       "straight arm is a singularity");
  expect(std::abs(arm.jacobian_determinant(0.4, radians(45.0))) > 0.01,
         "bent arm has nonzero Jacobian determinant");
}

void test_dynamics_and_trajectory() {
  const JointTorque torque =
      inverse_dynamics_2r(ArmDynamics2R{}, {0.3, 0.5}, {0.0, 0.0}, {0.0, 0.0});
  expect(torque.tau1_nm > torque.tau2_nm && torque.tau2_nm > 0.0,
         "gravity torque reflects the two-link load");
  const TrajectorySample start = quintic(0.0, 1.0, 2.0, 0.0);
  const TrajectorySample mid = quintic(0.0, 1.0, 2.0, 1.0);
  const TrajectorySample end = quintic(0.0, 1.0, 2.0, 2.0);
  near(start.velocity, 0.0, 1e-12, "trajectory starts at rest");
  near(mid.position, 0.5, 1e-12, "trajectory midpoint position");
  near(mid.velocity, 0.9375, 1e-12, "trajectory midpoint velocity");
  near(end.position, 1.0, 1e-12, "trajectory reaches target");
  near(end.velocity, 0.0, 1e-12, "trajectory ends at rest");
}

void test_control_and_fusion() {
  Pid pid(2.0, 6.0, 0.01, -1.0, 1.0);
  double output = 0.0;
  double motor_speed = 0.0;
  constexpr double dt = 0.01;
  for (int i = 0; i < 300; ++i) {
    output = pid.step(1.0, motor_speed, dt);
    motor_speed += dt * (output - motor_speed) / 0.12;
    expect(output >= -1.0 && output <= 1.0, "PID output stays within bounds");
  }
  expect(motor_speed > 0.98, "PID closes the simulated motor speed loop");

  const DiscreteStateSpace2 motor_model{
      {1.0, 0.01, 0.0, 0.95}, {0.0, 0.05}, {1.0, 0.0}, 0.0};
  const auto next_state = motor_model.step({0.0, 0.0}, 1.0);
  near(next_state[0], 0.0, 1e-12, "state-space motor position state");
  near(next_state[1], 0.05, 1e-12, "state-space motor velocity state");
  near(motor_model.output(next_state, 0.0), 0.0, 1e-12,
       "state-space output equation");

  PositionVelocityKalman filter(0.05, 0.02);
  const double initial_variance = filter.position_variance();
  for (int i = 0; i < 100; ++i) {
    const double dt_s = 0.01;
    const double acceleration = 0.2;
    filter.predict(acceleration, dt_s);
    const double t = (i + 1) * dt_s;
    filter.update_position(0.5 * acceleration * t * t +
                           0.01 * std::sin(static_cast<double>(i)));
  }
  const PositionVelocity estimate = filter.estimate();
  expect(filter.position_variance() < initial_variance,
         "position measurements reduce filter uncertainty");
  near(estimate.position_m, 0.10, 0.03, "sensor fusion tracks position");
  near(estimate.velocity_m_s, 0.2, 0.06, "sensor fusion tracks velocity");
}

void test_odometry_planning_and_perception() {
  constexpr double r = 0.05;
  constexpr double tpr = 2048.0;
  const Pose2 pose = integrate_diff_drive(
      {}, 0.5 / (2.0 * kPi * r) * tpr, 0.6 / (2.0 * kPi * r) * tpr,
      r, 0.30, tpr);
  near(pose.yaw_rad, 1.0 / 3.0, 1e-9, "encoder odometry yaw");
  expect(pose.x_m > 0.5 && pose.y_m > 0.0, "curved odometry advances in x and y");

  const auto path = astar_path(8, 7, {{3, 1}, {3, 2}, {3, 3}, {3, 4}}, {0, 0},
                               {7, 6});
  expect(path.size() > 2 && path.front() == GridPoint{0, 0} &&
             path.back() == GridPoint{7, 6},
         "A* returns a route between free cells");
  expect(astar_path(3, 3, {{1, 0}, {1, 1}, {1, 2}}, {0, 1}, {2, 1}).empty(),
         "A* reports a blocked route");

  const auto hit = nearest_obstacle(
      {std::numeric_limits<double>::infinity(), 2.0, 0.1, 1.25, 9.0},
      -0.4, 0.2, 0.12, 8.0);
  expect(hit.has_value(), "LiDAR detector finds valid returns");
  near(hit->range_m, 1.25, 1e-12, "LiDAR detector ignores too-close/out-of-range returns");
  near(hit->bearing_rad, 0.2, 1e-12, "LiDAR bearing uses scan geometry");

  OccupancyGrid2D map(20, 10, 0.1);
  map.integrate_hit({2, 2}, 1.0, 0.0, 0.0);
  expect(map.value_at({5, 2}) < 0, "range ray marks traversed cells free");
  expect(map.value_at({12, 2}) > 0, "range ray marks its endpoint occupied");
  const std::vector<Rgb8> frame{{255, 0, 0}, {220, 20, 30}, {0, 255, 0},
                                {180, 10, 10}};
  expect(count_color_pixels(frame, {200, 0, 0}, {255, 40, 40}) == 2,
         "camera threshold counts pixels inside the RGB window");
}

void test_reinforcement_learning() {
  const QLearningResult result = learn_line_maze(2026U, 300);
  expect(result.learned_path.front() == 0 && result.learned_path.back() == 4,
         "Q-learning policy reaches the goal in the seeded line maze");
  expect(result.episodes == 300, "Q-learning records its training budget");
}

struct I2cFixture {
  std::uint8_t expected_address{0x48U};
  std::uint8_t expected_register{0x00U};
  std::uint16_t register_value{0x1900U};
  bool fail{};
};

bool read_i2c_fixture(void *context, std::uint8_t address,
                      std::uint8_t register_address, std::uint16_t *value) {
  auto *fixture = static_cast<I2cFixture *>(context);
  if (fixture->fail || address != fixture->expected_address ||
      register_address != fixture->expected_register || value == nullptr)
    return false;
  *value = fixture->register_value;
  return true;
}

void test_embedded_drivers() {
  gpio_port_t port{};
  expect(led_configure_output(&port, 5U), "GPIO config accepts a valid pin");
  expect((port.moder & (3U << 10U)) == (1U << 10U),
         "GPIO config sets pin 5 to output mode");
  expect(led_write(&port, 5U, true) && port.odr == (1U << 5U),
         "LED writes output high");
  expect(led_toggle(&port, 5U) && port.odr == 0U, "LED toggles output low");
  expect(!led_configure_output(&port, 16U), "GPIO rejects an invalid mode pin");

  expect(tmp102_register_to_millidegrees(0x1900U) == 25000,
         "TMP102 decodes +25.000 C");
  expect(tmp102_register_to_millidegrees(0xF600U) == -10000,
         "TMP102 decodes -10.000 C");
  I2cFixture fixture{};
  std::int32_t temperature{};
  expect(tmp102_read_millidegrees(read_i2c_fixture, &fixture, 0x48U,
                                  &temperature) &&
             temperature == 25000,
         "TMP102 reader requests the I2C temperature register");
  fixture.fail = true;
  expect(!tmp102_read_millidegrees(read_i2c_fixture, &fixture, 0x48U,
                                   &temperature),
         "TMP102 reader propagates I2C failure");
  expect(thermistor_adc_to_millidegrees(512U, 1024U, 3300U, 10000.0, 3950.0,
                                        10000.0, 298.15, &temperature),
         "thermistor conversion accepts a midscale ADC sample");
  expect(temperature == 25000, "10 kOhm thermistor midpoint is 25 C");
  expect(!thermistor_adc_to_millidegrees(1024U, 1024U, 3300U, 10000.0,
                                         3950.0, 10000.0, 298.15,
                                         &temperature),
         "thermistor conversion rejects a saturated ADC sample");
  expect(pwm_auto_reload(72000000U, 71U, 20000U) == 49U,
         "72 MHz timer computes ARR=49 for 20 kHz PWM");
  expect(pwm_compare_from_basis_points(49U, 6000U) == 30U,
         "60 percent PWM maps to compare=30");
  expect(pwm_compare_from_basis_points(49U, 12000U) == 50U,
         "PWM duty clamps to full scale");
  bool input_a{};
  bool input_b{};
  std::uint16_t duty{};
  expect(motor_hbridge_from_basis_points(6500, &input_a, &input_b, &duty) &&
             input_a && !input_b && duty == 6500U,
         "H-bridge command maps positive torque to forward PWM");
  expect(motor_hbridge_from_basis_points(-2500, &input_a, &input_b, &duty) &&
             !input_a && input_b && duty == 2500U,
         "H-bridge command maps negative torque to reverse PWM");
  expect(!motor_hbridge_from_basis_points(15000, &input_a, &input_b, &duty),
         "H-bridge rejects an out-of-range command");
  expect(uart_brr_from_clock(48000000U, 115200U) == 417U &&
             uart_actual_baud(48000000U, 417U) == 115107U,
         "UART computes the nearest 48 MHz / 115200 baud divisor");

  uart_ring_t ring{};
  uart_ring_init(&ring);
  const std::uint8_t text[] = {'R', 'O', 'B', 'O', 'T'};
  for (const auto byte : text)
    expect(uart_ring_push_isr(&ring, byte), "UART ring accepts available byte");
  for (const auto expected : text) {
    std::uint8_t actual{};
    expect(uart_ring_pop(&ring, &actual) && actual == expected,
           "UART ring preserves byte order");
  }
  std::uint8_t unused{};
  expect(!uart_ring_pop(&ring, &unused), "UART ring reports empty");
  const std::uint8_t crc_text[] = "123456789";
  expect(crc16_ccitt(crc_text, sizeof(crc_text) - 1U) == 0x29B1U,
         "CRC-16/CCITT-FALSE matches reference vector");
}

struct MemoryCard {
  std::array<std::array<std::uint8_t, LOGGER_SECTOR_BYTES>, 4> sectors{};
  bool fail{};
};

bool write_memory_sector(void *context, std::uint32_t sector_index,
                         const std::uint8_t sector[LOGGER_SECTOR_BYTES]) {
  auto *card = static_cast<MemoryCard *>(context);
  if (card->fail || sector_index >= card->sectors.size()) return false;
  std::copy(sector, sector + LOGGER_SECTOR_BYTES, card->sectors[sector_index].begin());
  return true;
}

void test_sector_logger() {
  MemoryCard card{};
  data_logger_t logger{};
  data_logger_init(&logger, write_memory_sector, &card, 1U);
  expect(data_logger_append(&logger, 1234U, 23450, -17),
         "logger writes a bounded sector record");
  std::uint32_t time{};
  std::int32_t temperature{};
  std::int32_t ticks{};
  expect(data_logger_decode_record(card.sectors[1].data(), &time, &temperature,
                                   &ticks),
         "logger record passes CRC on readback");
  expect(time == 1234U && temperature == 23450 && ticks == -17,
         "logger round-trips timestamp, temperature, and signed ticks");
  card.fail = true;
  expect(!data_logger_append(&logger, 1235U, 23450, -16) &&
             logger.failed_writes == 1U && logger.next_sector == 2U,
         "logger reports I/O failure without advancing the sector");
  card.sectors[1][8] ^= 0x01U;
  expect(!data_logger_decode_record(card.sectors[1].data(), &time, &temperature,
                                    &ticks),
         "logger rejects corrupted records");
}

void test_rtos_primitives() {
  BoundedQueue<int, 2> queue;
  expect(queue.try_push(4) && queue.try_push(9), "bounded queue accepts capacity");
  expect(!queue.try_push(12), "bounded queue rejects overflow");
  expect(queue.try_pop() == 4 && queue.try_pop() == 9,
         "bounded queue preserves FIFO order");
  expect(!queue.try_pop().has_value(), "bounded queue reports empty");

  const std::vector<ScheduledTask> tasks{{1, 1, 1}, {2, 5, 2}, {3, 3, 3}};
  expect(highest_priority_ready_task(tasks, 2) == 2,
         "fixed-priority scheduler selects the highest ready task");
  expect(highest_priority_ready_task(tasks, 1) == 1,
         "scheduler skips tasks outside their release period");
  CountingSemaphore semaphore(2, 0);
  expect(!semaphore.try_acquire(), "semaphore blocks when count is zero");
  expect(semaphore.release(2) && !semaphore.release(),
         "semaphore enforces its maximum count");
  expect(semaphore.acquire_for(std::chrono::milliseconds(20)) &&
             semaphore.try_acquire() && !semaphore.try_acquire(),
         "semaphore consumes released tokens");

  BoundedQueue<int, 8> pipeline;
  std::atomic<bool> ok{true};
  std::thread producer([&] {
    for (int value = 0; value < 500; ++value) {
      if (!pipeline.push_for(value, std::chrono::seconds(1))) {
        ok.store(false);
        pipeline.push_for(-1, std::chrono::seconds(1));
        return;
      }
    }
    pipeline.push_for(-1, std::chrono::seconds(1));
  });
  std::thread consumer([&] {
    int expected = 0;
    while (true) {
      const auto value = pipeline.pop_for(std::chrono::seconds(1));
      if (!value) {
        ok.store(false);
        return;
      }
      if (*value == -1) return;
      if (*value != expected++) ok.store(false);
    }
  });
  producer.join();
  consumer.join();
  expect(ok.load(), "producer and consumer exchange 500 ordered samples");
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, void (*)()>> tests{
      {"coordinate frames", test_coordinate_frames},
      {"kinematics and singularities", test_planar_kinematics},
      {"dynamics and trajectories", test_dynamics_and_trajectory},
      {"control and sensor fusion", test_control_and_fusion},
      {"odometry, planning, and perception", test_odometry_planning_and_perception},
      {"reinforcement learning", test_reinforcement_learning},
      {"embedded drivers", test_embedded_drivers},
      {"sector data logger", test_sector_logger},
      {"RTOS primitives", test_rtos_primitives}};
  int passed = 0;
  for (const auto &[name, test] : tests) {
    try {
      test();
      ++passed;
      std::cout << "[PASS] " << name << '\n';
    } catch (const std::exception &exception) {
      std::cerr << "[FAIL] " << name << ": " << exception.what() << '\n';
    }
  }
  std::cout << passed << '/' << tests.size() << " suites passed; " << assertions
            << " assertions\n";
  return passed == static_cast<int>(tests.size()) ? 0 : 1;
}
