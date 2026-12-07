cmake_minimum_required(VERSION 3.8)
project(b2w_safety)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(safety_monitor src/safety_monitor.cpp)
ament_target_dependencies(safety_monitor
  rclcpp std_msgs geometry_msgs sensor_msgs
)

install(TARGETS safety_monitor
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(scan_gate_test test/test_scan_gate.cpp)
  target_include_directories(scan_gate_test PRIVATE src)
  target_compile_options(scan_gate_test PRIVATE -UNDEBUG)
  add_test(NAME scan_gate_test COMMAND scan_gate_test)
endif()

ament_package()
