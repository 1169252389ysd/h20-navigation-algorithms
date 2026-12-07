cmake_minimum_required(VERSION 3.8)
project(daohang_rviz_panel)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pluginlib REQUIRED)

# Qt：rviz 面板的 UI 部分
set(CMAKE_AUTOMOC ON)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_library(${PROJECT_NAME} SHARED
  src/mission_panel.cpp
  src/obstacle_box_tool.cpp
  # 头文件必须列进 sources，AUTOMOC 才会扫描其中的 Q_OBJECT 并生成 moc_*.cpp。
  # 只靠 cpp 里的 #include 是不够的：include 带了目录前缀时 AUTOMOC 的同名匹配会失败，
  # 结果是 moc 文件为空、vtable 缺失，加载时报 undefined symbol _ZTV...
  include/daohang_rviz_panel/mission_panel.hpp
  include/daohang_rviz_panel/obstacle_box_tool.hpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rviz_common
  rviz_rendering
  sensor_msgs
  std_msgs
  geometry_msgs
  visualization_msgs
  pluginlib
)

target_link_libraries(${PROJECT_NAME} Qt5::Widgets)

# 注册为 rviz_common 插件
pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

ament_package()
