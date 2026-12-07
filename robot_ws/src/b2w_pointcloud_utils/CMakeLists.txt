cmake_minimum_required(VERSION 3.8)
project(b2w_pointcloud_utils)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)

add_executable(reliable_pointcloud_to_laserscan
  src/reliable_pointcloud_to_laserscan.cpp)
ament_target_dependencies(reliable_pointcloud_to_laserscan
  rclcpp sensor_msgs tf2 tf2_ros tf2_sensor_msgs)
target_compile_features(reliable_pointcloud_to_laserscan PUBLIC cxx_std_17)
install(TARGETS reliable_pointcloud_to_laserscan
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
