#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace portfolio {

constexpr double kPi = 3.14159265358979323846;
double radians(double degrees);
double degrees(double radians_value);

struct Vec2 {
  double x{};
  double y{};
};

struct Vec3 {
  double x{};
  double y{};
  double z{};
};

double norm(Vec2 value);
double norm(Vec3 value);

struct Quaternion {
  double w{1.0};
  double x{};
  double y{};
  double z{};

  static Quaternion from_yaw(double yaw);
  Quaternion normalized() const;
  Quaternion conjugate() const;
  Quaternion operator*(const Quaternion &other) const;
  Vec3 rotate(Vec3 value) const;
};

struct Transform3 {
  Quaternion rotation{};
  Vec3 translation{};

  Vec3 apply(Vec3 point) const;
  Transform3 inverse() const;
  Transform3 operator*(const Transform3 &other) const;
};

struct Arm2R {
  double link1_m{0.35};
  double link2_m{0.25};
  Vec2 forward(double q1_rad, double q2_rad) const;
  std::optional<std::array<double, 2>> inverse(Vec2 target,
                                               bool elbow_up = true) const;
  std::array<double, 4> jacobian(double q1_rad, double q2_rad) const;
  double jacobian_determinant(double q1_rad, double q2_rad) const;
};

struct ArmDynamics2R {
  double link1_m{0.35};
  double m1_kg{1.2};
  double m2_kg{0.8};
  double lc1_m{0.17};
  double lc2_m{0.12};
  double i1_kg_m2{0.018};
  double i2_kg_m2{0.006};
  double gravity_m_s2{9.80665};
};

struct JointTorque {
  double tau1_nm{};
  double tau2_nm{};
};

JointTorque inverse_dynamics_2r(const ArmDynamics2R &robot,
                                const std::array<double, 2> &q_rad,
                                const std::array<double, 2> &qd_rad_s,
                                const std::array<double, 2> &qdd_rad_s2);

struct TrajectorySample {
  double position{};
  double velocity{};
  double acceleration{};
};

TrajectorySample quintic(double start, double finish, double duration_s,
                         double time_s);

class Pid {
 public:
  Pid(double kp, double ki, double kd, double min_output, double max_output);
  double step(double setpoint, double measurement, double dt_s);
  void reset();

 private:
  double kp_;
  double ki_;
  double kd_;
  double min_output_;
  double max_output_;
  double integral_{};
  double previous_error_{};
  bool has_previous_{};
};

struct PositionVelocity {
  double position_m{};
  double velocity_m_s{};
};

struct DiscreteStateSpace2 {
  std::array<double, 4> a{};
  std::array<double, 2> b{};
  std::array<double, 2> c{};
  double d{};

  std::array<double, 2> step(const std::array<double, 2> &state,
                             double input) const;
  double output(const std::array<double, 2> &state, double input) const;
};

class PositionVelocityKalman {
 public:
  PositionVelocityKalman(double acceleration_noise_m_s2,
                         double position_noise_m);
  void predict(double acceleration_m_s2, double dt_s);
  void update_position(double measured_position_m);
  PositionVelocity estimate() const;
  double position_variance() const;

 private:
  PositionVelocity state_{};
  double p00_{1.0};
  double p01_{};
  double p10_{};
  double p11_{1.0};
  double acceleration_variance_;
  double measurement_variance_;
};

struct Pose2 {
  double x_m{};
  double y_m{};
  double yaw_rad{};
};

Pose2 integrate_diff_drive(Pose2 pose, double left_ticks, double right_ticks,
                           double wheel_radius_m, double wheel_base_m,
                           double ticks_per_revolution);

struct GridPoint {
  int x{};
  int y{};
  bool operator==(const GridPoint &) const = default;
};

std::vector<GridPoint> astar_path(int width, int height,
                                  const std::vector<GridPoint> &obstacles,
                                  GridPoint start, GridPoint goal);

struct RangeHit {
  double range_m{};
  double bearing_rad{};
};

std::optional<RangeHit>
nearest_obstacle(const std::vector<double> &ranges_m,
                 double angle_min_rad, double angle_increment_rad,
                 double min_valid_m, double max_valid_m);

class OccupancyGrid2D {
 public:
  OccupancyGrid2D(int width, int height, double resolution_m);
  void integrate_hit(GridPoint origin_cell, double range_m,
                     double bearing_rad, double robot_yaw_rad);
  int value_at(GridPoint cell) const;
  int width() const;
  int height() const;

 private:
  int width_;
  int height_;
  double resolution_m_;
  std::vector<int> log_odds_;
};

struct Rgb8 {
  std::uint8_t r{};
  std::uint8_t g{};
  std::uint8_t b{};
};

std::size_t count_color_pixels(const std::vector<Rgb8> &pixels,
                               Rgb8 lower_bound, Rgb8 upper_bound);

struct QLearningResult {
  std::array<double, 2> q_values{};
  std::vector<int> learned_path;
  int episodes{};
};

QLearningResult learn_line_maze(std::uint32_t seed, int episodes = 300);

}  // namespace portfolio
