#include <cmath>
#include <chrono>
#include <functional>
#include <memory>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

class SensorBridge final : public rclcpp::Node {
 public:
  SensorBridge() : Node("portfolio_sensor_bridge") {
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/wheel/odometry", 10);
    timer_ = create_wall_timer(std::chrono::milliseconds(10),
                               std::bind(&SensorBridge::publish_sample, this));
  }

 private:
  void publish_sample() {
    constexpr double dt = 0.01;
    constexpr double linear_acceleration = 0.20;
    constexpr double angular_velocity = 0.05;
    time_s_ += dt;

    const auto stamp = now();
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stamp;
    imu.header.frame_id = "imu_link";
    imu.linear_acceleration.x = linear_acceleration;
    imu.angular_velocity.z = angular_velocity;
    imu.orientation.w = 1.0;
    imu_pub_->publish(imu);

    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = "odom";
    odometry.child_frame_id = "base_link";
    odometry.pose.pose.position.x =
        0.5 * linear_acceleration * time_s_ * time_s_;
    odometry.pose.pose.orientation.w = 1.0;
    odometry.twist.twist.linear.x = linear_acceleration * time_s_;
    odometry.twist.twist.angular.z = angular_velocity;
    odom_pub_->publish(odometry);
  }

  double time_s_{};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SensorBridge>());
  rclcpp::shutdown();
  return 0;
}
