cmake_minimum_required(VERSION 3.8)
project(robot_sensor_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_executable(sensor_bridge src/sensor_bridge.cpp)
ament_target_dependencies(sensor_bridge rclcpp sensor_msgs nav_msgs)
install(TARGETS sensor_bridge DESTINATION lib/${PROJECT_NAME})

ament_package()
