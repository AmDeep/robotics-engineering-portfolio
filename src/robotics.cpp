#include "portfolio/robotics.hpp"
#include "portfolio/rtos.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <random>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace portfolio {

double radians(double degrees_value) { return degrees_value * kPi / 180.0; }
double degrees(double radians_value) { return radians_value * 180.0 / kPi; }

double norm(Vec2 value) { return std::hypot(value.x, value.y); }
double norm(Vec3 value) { return std::sqrt(value.x * value.x + value.y * value.y +
                                           value.z * value.z); }

Quaternion Quaternion::from_yaw(double yaw) {
  return {std::cos(yaw / 2.0), 0.0, 0.0, std::sin(yaw / 2.0)};
}

Quaternion Quaternion::normalized() const {
  const double length = std::sqrt(w * w + x * x + y * y + z * z);
  if (length <= std::numeric_limits<double>::epsilon())
    throw std::invalid_argument("cannot normalize a zero quaternion");
  return {w / length, x / length, y / length, z / length};
}

Quaternion Quaternion::conjugate() const { return {w, -x, -y, -z}; }

Quaternion Quaternion::operator*(const Quaternion &other) const {
  return {w * other.w - x * other.x - y * other.y - z * other.z,
          w * other.x + x * other.w + y * other.z - z * other.y,
          w * other.y - x * other.z + y * other.w + z * other.x,
          w * other.z + x * other.y - y * other.x + z * other.w};
}

Vec3 Quaternion::rotate(Vec3 value) const {
  const Quaternion unit = normalized();
  const Quaternion vector{0.0, value.x, value.y, value.z};
  const Quaternion rotated = unit * vector * unit.conjugate();
  return {rotated.x, rotated.y, rotated.z};
}

Vec3 Transform3::apply(Vec3 point) const {
  const Vec3 rotated = rotation.rotate(point);
  return {rotated.x + translation.x, rotated.y + translation.y,
          rotated.z + translation.z};
}

Transform3 Transform3::inverse() const {
  const Quaternion inverse_rotation = rotation.normalized().conjugate();
  const Vec3 inverse_translation =
      inverse_rotation.rotate({-translation.x, -translation.y, -translation.z});
  return {inverse_rotation, inverse_translation};
}

Transform3 Transform3::operator*(const Transform3 &other) const {
  return {(rotation.normalized() * other.rotation.normalized()).normalized(),
          apply(other.translation)};
}

Vec2 Arm2R::forward(double q1_rad, double q2_rad) const {
  return {link1_m * std::cos(q1_rad) + link2_m * std::cos(q1_rad + q2_rad),
          link1_m * std::sin(q1_rad) + link2_m * std::sin(q1_rad + q2_rad)};
}

std::optional<std::array<double, 2>> Arm2R::inverse(Vec2 target,
                                                   bool elbow_up) const {
  const double l1 = link1_m;
  const double l2 = link2_m;
  if (l1 <= 0.0 || l2 <= 0.0) return std::nullopt;
  const double c2_raw =
      (target.x * target.x + target.y * target.y - l1 * l1 - l2 * l2) /
      (2.0 * l1 * l2);
  if (c2_raw < -1.0 - 1e-12 || c2_raw > 1.0 + 1e-12)
    return std::nullopt;
  const double c2 = std::clamp(c2_raw, -1.0, 1.0);
  const double q2 = std::atan2((elbow_up ? -1.0 : 1.0) *
                                   std::sqrt(std::max(0.0, 1.0 - c2 * c2)),
                               c2);
  const double q1 = std::atan2(target.y, target.x) -
                    std::atan2(l2 * std::sin(q2), l1 + l2 * std::cos(q2));
  return std::array<double, 2>{q1, q2};
}

std::array<double, 4> Arm2R::jacobian(double q1_rad, double q2_rad) const {
  const double q12 = q1_rad + q2_rad;
  return {-link1_m * std::sin(q1_rad) - link2_m * std::sin(q12),
          -link2_m * std::sin(q12),
          link1_m * std::cos(q1_rad) + link2_m * std::cos(q12),
          link2_m * std::cos(q12)};
}

double Arm2R::jacobian_determinant(double, double q2_rad) const {
  return link1_m * link2_m * std::sin(q2_rad);
}

JointTorque inverse_dynamics_2r(const ArmDynamics2R &r,
                                const std::array<double, 2> &q,
                                const std::array<double, 2> &qd,
                                const std::array<double, 2> &qdd) {
  const double c2 = std::cos(q[1]);
  const double s2 = std::sin(q[1]);
  const double coupling = r.m2_kg * r.lc1_m * r.lc2_m;
  const double m11 =
      r.i1_kg_m2 + r.i2_kg_m2 + r.m1_kg * r.lc1_m * r.lc1_m +
      r.m2_kg * (r.lc1_m * r.lc1_m + r.lc2_m * r.lc2_m +
                 2.0 * r.lc1_m * r.lc2_m * c2);
  const double m12 = r.i2_kg_m2 +
                     r.m2_kg * (r.lc2_m * r.lc2_m + r.lc1_m * r.lc2_m * c2);
  const double m22 = r.i2_kg_m2 + r.m2_kg * r.lc2_m * r.lc2_m;
  const double h = -coupling * s2;
  const double c1 = h * (2.0 * qd[0] * qd[1] + qd[1] * qd[1]);
  const double c2_term = -h * qd[0] * qd[0];
  const double g1 =
      (r.m1_kg * r.lc1_m + r.m2_kg * r.link1_m) * r.gravity_m_s2 *
          std::cos(q[0]) +
      r.m2_kg * r.lc2_m * r.gravity_m_s2 * std::cos(q[0] + q[1]);
  const double g2 = r.m2_kg * r.lc2_m * r.gravity_m_s2 * std::cos(q[0] + q[1]);
  return {m11 * qdd[0] + m12 * qdd[1] + c1 + g1,
          m12 * qdd[0] + m22 * qdd[1] + c2_term + g2};
}

TrajectorySample quintic(double start, double finish, double duration_s,
                         double time_s) {
  if (duration_s <= 0.0) throw std::invalid_argument("duration must be positive");
  const double u = std::clamp(time_s / duration_s, 0.0, 1.0);
  const double delta = finish - start;
  const double u2 = u * u;
  const double u3 = u2 * u;
  const double u4 = u3 * u;
  const double u5 = u4 * u;
  const double s = 10.0 * u3 - 15.0 * u4 + 6.0 * u5;
  const double ds = 30.0 * u2 - 60.0 * u3 + 30.0 * u4;
  const double dds = 60.0 * u - 180.0 * u2 + 120.0 * u3;
  return {start + delta * s, delta * ds / duration_s,
          delta * dds / (duration_s * duration_s)};
}

Pid::Pid(double kp, double ki, double kd, double min_output, double max_output)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      min_output_(min_output),
      max_output_(max_output) {
  if (min_output > max_output)
    throw std::invalid_argument("minimum output exceeds maximum output");
}

double Pid::step(double setpoint, double measurement, double dt_s) {
  if (dt_s <= 0.0) throw std::invalid_argument("dt must be positive");
  const double error = setpoint - measurement;
  const double derivative = has_previous_ ? (error - previous_error_) / dt_s : 0.0;
  const double candidate_integral = integral_ + error * dt_s;
  const double unconstrained =
      kp_ * error + ki_ * candidate_integral + kd_ * derivative;
  const double output = std::clamp(unconstrained, min_output_, max_output_);
  if (output == unconstrained || (output == max_output_ && error < 0.0) ||
      (output == min_output_ && error > 0.0))
    integral_ = candidate_integral;
  previous_error_ = error;
  has_previous_ = true;
  return output;
}

void Pid::reset() {
  integral_ = 0.0;
  previous_error_ = 0.0;
  has_previous_ = false;
}

PositionVelocityKalman::PositionVelocityKalman(double acceleration_noise_m_s2,
                                               double position_noise_m)
    : acceleration_variance_(acceleration_noise_m_s2 *
                             acceleration_noise_m_s2),
      measurement_variance_(position_noise_m * position_noise_m) {
  if (acceleration_noise_m_s2 < 0.0 || position_noise_m <= 0.0)
    throw std::invalid_argument("noise standard deviations must be valid");
}

void PositionVelocityKalman::predict(double acceleration_m_s2, double dt_s) {
  if (dt_s <= 0.0) throw std::invalid_argument("dt must be positive");
  state_.position_m += state_.velocity_m_s * dt_s +
                       0.5 * acceleration_m_s2 * dt_s * dt_s;
  state_.velocity_m_s += acceleration_m_s2 * dt_s;

  const double old_p00 = p00_;
  const double old_p01 = p01_;
  const double old_p10 = p10_;
  const double old_p11 = p11_;
  const double dt2 = dt_s * dt_s;
  p00_ = old_p00 + dt_s * (old_p01 + old_p10) + dt2 * old_p11 +
         acceleration_variance_ * dt2 * dt2 / 4.0;
  p01_ = old_p01 + dt_s * old_p11 +
         acceleration_variance_ * dt2 * dt_s / 2.0;
  p10_ = old_p10 + dt_s * old_p11 +
         acceleration_variance_ * dt2 * dt_s / 2.0;
  p11_ = old_p11 + acceleration_variance_ * dt2;
}

void PositionVelocityKalman::update_position(double measured_position_m) {
  const double innovation_variance = p00_ + measurement_variance_;
  const double k0 = p00_ / innovation_variance;
  const double k1 = p10_ / innovation_variance;
  const double innovation = measured_position_m - state_.position_m;
  state_.position_m += k0 * innovation;
  state_.velocity_m_s += k1 * innovation;
  const double old_p00 = p00_;
  const double old_p01 = p01_;
  p00_ -= k0 * old_p00;
  p01_ -= k0 * old_p01;
  p10_ -= k1 * old_p00;
  p11_ -= k1 * old_p01;
}

PositionVelocity PositionVelocityKalman::estimate() const { return state_; }
double PositionVelocityKalman::position_variance() const { return p00_; }

std::array<double, 2> DiscreteStateSpace2::step(
    const std::array<double, 2> &state, double input) const {
  return {a[0] * state[0] + a[1] * state[1] + b[0] * input,
          a[2] * state[0] + a[3] * state[1] + b[1] * input};
}

double DiscreteStateSpace2::output(const std::array<double, 2> &state,
                                  double input) const {
  return c[0] * state[0] + c[1] * state[1] + d * input;
}

Pose2 integrate_diff_drive(Pose2 pose, double left_ticks, double right_ticks,
                           double wheel_radius_m, double wheel_base_m,
                           double ticks_per_revolution) {
  if (wheel_radius_m <= 0.0 || wheel_base_m <= 0.0 ||
      ticks_per_revolution <= 0.0)
    throw std::invalid_argument("wheel geometry and encoder resolution must be positive");
  const double meters_per_tick = 2.0 * kPi * wheel_radius_m / ticks_per_revolution;
  const double dl = left_ticks * meters_per_tick;
  const double dr = right_ticks * meters_per_tick;
  const double ds = (dl + dr) / 2.0;
  const double dtheta = (dr - dl) / wheel_base_m;
  if (std::abs(dtheta) < 1e-9) {
    pose.x_m += ds * std::cos(pose.yaw_rad);
    pose.y_m += ds * std::sin(pose.yaw_rad);
  } else {
    const double radius = ds / dtheta;
    pose.x_m += radius * (std::sin(pose.yaw_rad + dtheta) -
                          std::sin(pose.yaw_rad));
    pose.y_m -= radius * (std::cos(pose.yaw_rad + dtheta) -
                          std::cos(pose.yaw_rad));
  }
  pose.yaw_rad = std::remainder(pose.yaw_rad + dtheta, 2.0 * kPi);
  return pose;
}

namespace {
struct GridHash {
  std::size_t operator()(GridPoint p) const {
    const std::size_t hx = std::hash<int>{}(p.x);
    const std::size_t hy = std::hash<int>{}(p.y);
    return hx ^ (hy + 0x9e3779b9U + (hx << 6U) + (hx >> 2U));
  }
};

struct QueueNode {
  GridPoint point;
  int cost;
  int estimate;
  bool operator<(const QueueNode &other) const {
    return estimate > other.estimate;
  }
};

int manhattan(GridPoint a, GridPoint b) {
  return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}
}  // namespace

std::vector<GridPoint> astar_path(int width, int height,
                                  const std::vector<GridPoint> &obstacles,
                                  GridPoint start, GridPoint goal) {
  const auto in_bounds = [width, height](GridPoint p) {
    return p.x >= 0 && p.y >= 0 && p.x < width && p.y < height;
  };
  if (width <= 0 || height <= 0 || !in_bounds(start) || !in_bounds(goal))
    return {};
  std::unordered_set<GridPoint, GridHash> blocked(obstacles.begin(), obstacles.end());
  if (blocked.contains(start) || blocked.contains(goal)) return {};

  std::priority_queue<QueueNode> open;
  std::unordered_map<GridPoint, int, GridHash> cost;
  std::unordered_map<GridPoint, GridPoint, GridHash> parent;
  open.push({start, 0, manhattan(start, goal)});
  cost[start] = 0;
  constexpr std::array<GridPoint, 4> directions{
      GridPoint{1, 0}, GridPoint{-1, 0}, GridPoint{0, 1}, GridPoint{0, -1}};
  bool found = false;
  while (!open.empty()) {
    const QueueNode current = open.top();
    open.pop();
    if (current.point == goal) {
      found = true;
      break;
    }
    if (current.cost != cost[current.point]) continue;
    for (const GridPoint step : directions) {
      const GridPoint next{current.point.x + step.x, current.point.y + step.y};
      if (!in_bounds(next) || blocked.contains(next)) continue;
      const int next_cost = current.cost + 1;
      const auto known = cost.find(next);
      if (known == cost.end() || next_cost < known->second) {
        cost[next] = next_cost;
        parent[next] = current.point;
        open.push({next, next_cost, next_cost + manhattan(next, goal)});
      }
    }
  }
  if (!found) return {};
  std::vector<GridPoint> path;
  for (GridPoint p = goal;; p = parent.at(p)) {
    path.push_back(p);
    if (p == start) break;
  }
  std::reverse(path.begin(), path.end());
  return path;
}

std::optional<RangeHit> nearest_obstacle(const std::vector<double> &ranges_m,
                                         double angle_min_rad,
                                         double angle_increment_rad,
                                         double min_valid_m,
                                         double max_valid_m) {
  if (min_valid_m < 0.0 || max_valid_m < min_valid_m)
    throw std::invalid_argument("invalid range bounds");
  std::optional<RangeHit> nearest;
  for (std::size_t i = 0; i < ranges_m.size(); ++i) {
    const double range = ranges_m[i];
    if (!std::isfinite(range) || range < min_valid_m || range > max_valid_m)
      continue;
    if (!nearest || range < nearest->range_m)
      nearest = RangeHit{range, angle_min_rad + angle_increment_rad * i};
  }
  return nearest;
}

namespace {
std::size_t checked_grid_size(int width, int height) {
  if (width <= 0 || height <= 0)
    throw std::invalid_argument("grid dimensions must be positive");
  const auto w = static_cast<std::size_t>(width);
  const auto h = static_cast<std::size_t>(height);
  if (w > std::numeric_limits<std::size_t>::max() / h)
    throw std::length_error("occupancy-grid dimensions overflow");
  return w * h;
}
}  // namespace

OccupancyGrid2D::OccupancyGrid2D(int width, int height, double resolution_m)
    : width_(width),
      height_(height),
      resolution_m_(resolution_m),
      log_odds_(checked_grid_size(width, height), 0) {
  if (resolution_m <= 0.0)
    throw std::invalid_argument("grid dimensions and resolution must be positive");
}

void OccupancyGrid2D::integrate_hit(GridPoint origin, double range_m,
                                    double bearing_rad, double robot_yaw_rad) {
  if (range_m <= 0.0) throw std::invalid_argument("range must be positive");
  const double angle = robot_yaw_rad + bearing_rad;
  const GridPoint target{
      origin.x + static_cast<int>(std::lround(range_m * std::cos(angle) /
                                             resolution_m_)),
      origin.y + static_cast<int>(std::lround(range_m * std::sin(angle) /
                                             resolution_m_))};
  int x = origin.x;
  int y = origin.y;
  const int dx = std::abs(target.x - origin.x);
  const int sx = origin.x < target.x ? 1 : -1;
  const int dy = -std::abs(target.y - origin.y);
  const int sy = origin.y < target.y ? 1 : -1;
  int error = dx + dy;
  while (x != target.x || y != target.y) {
    if (x >= 0 && y >= 0 && x < width_ && y < height_) {
      int &cell = log_odds_[static_cast<std::size_t>(y * width_ + x)];
      cell = std::max(-10, cell - 1);
    }
    const int twice_error = 2 * error;
    if (twice_error >= dy) {
      error += dy;
      x += sx;
    }
    if (twice_error <= dx) {
      error += dx;
      y += sy;
    }
    if (x < 0 || y < 0 || x >= width_ || y >= height_) return;
  }
  int &hit = log_odds_[static_cast<std::size_t>(y * width_ + x)];
  hit = std::min(10, hit + 3);
}

int OccupancyGrid2D::value_at(GridPoint cell) const {
  if (cell.x < 0 || cell.y < 0 || cell.x >= width_ || cell.y >= height_)
    throw std::out_of_range("occupancy-grid cell is outside the map");
  return log_odds_[static_cast<std::size_t>(cell.y * width_ + cell.x)];
}

int OccupancyGrid2D::width() const { return width_; }
int OccupancyGrid2D::height() const { return height_; }

std::size_t count_color_pixels(const std::vector<Rgb8> &pixels, Rgb8 lower,
                               Rgb8 upper) {
  if (lower.r > upper.r || lower.g > upper.g || lower.b > upper.b)
    throw std::invalid_argument("color threshold lower bound exceeds upper bound");
  return static_cast<std::size_t>(std::count_if(
      pixels.begin(), pixels.end(), [lower, upper](Rgb8 pixel) {
        return pixel.r >= lower.r && pixel.r <= upper.r &&
               pixel.g >= lower.g && pixel.g <= upper.g &&
               pixel.b >= lower.b && pixel.b <= upper.b;
      }));
}

QLearningResult learn_line_maze(std::uint32_t seed, int episodes) {
  if (episodes <= 0) throw std::invalid_argument("episodes must be positive");
  constexpr int states = 5;
  constexpr int goal = states - 1;
  constexpr double alpha = 0.2;
  constexpr double gamma = 0.9;
  constexpr double epsilon = 0.12;
  std::array<std::array<double, 2>, states> q{};
  std::mt19937 generator(seed);
  std::uniform_real_distribution<double> real(0.0, 1.0);
  std::uniform_int_distribution<int> action(0, 1);

  for (int episode = 0; episode < episodes; ++episode) {
    int state = 0;
    for (int step = 0; step < 20 && state != goal; ++step) {
      const int chosen_action =
          real(generator) < epsilon
              ? action(generator)
              : (q[state][0] >= q[state][1] ? 0 : 1);
      const int next_state = std::clamp(state + (chosen_action == 0 ? -1 : 1),
                                        0, goal);
      const double reward = next_state == goal ? 1.0 : -0.02;
      const double best_next = std::max(q[next_state][0], q[next_state][1]);
      q[state][chosen_action] +=
          alpha * (reward + gamma * best_next - q[state][chosen_action]);
      state = next_state;
    }
  }

  QLearningResult result;
  result.q_values = q[0];
  result.episodes = episodes;
  int state = 0;
  result.learned_path.push_back(state);
  for (int step = 0; step < 10 && state != goal; ++step) {
    const int next = q[state][0] >= q[state][1] ? state - 1 : state + 1;
    state = std::clamp(next, 0, goal);
    result.learned_path.push_back(state);
  }
  return result;
}

std::optional<int> highest_priority_ready_task(
    const std::vector<ScheduledTask> &tasks, int tick) {
  if (tick < 0) return std::nullopt;
  const ScheduledTask *best = nullptr;
  for (const auto &task : tasks) {
    if (task.period_ticks <= 0 || tick % task.period_ticks != 0) continue;
    if (best == nullptr || task.priority > best->priority ||
        (task.priority == best->priority && task.id < best->id))
      best = &task;
  }
  if (best == nullptr) return std::nullopt;
  return best->id;
}

CountingSemaphore::CountingSemaphore(std::size_t maximum, std::size_t initial)
    : count_(initial), maximum_(maximum) {
  if (maximum == 0 || initial > maximum)
    throw std::invalid_argument("semaphore count must be within a positive maximum");
}

bool CountingSemaphore::release(std::size_t count) {
  if (count == 0) return true;
  std::lock_guard<std::mutex> lock(mutex_);
  if (count > maximum_ - count_) return false;
  count_ += count;
  available_.notify_all();
  return true;
}

bool CountingSemaphore::try_acquire() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (count_ == 0) return false;
  --count_;
  return true;
}

}  // namespace portfolio
