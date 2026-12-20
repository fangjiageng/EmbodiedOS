cmake_minimum_required(VERSION 3.16)
project(embodied_core LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(urdf REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_executable(heartbeat_publisher src/heartbeat_publisher.cpp)
ament_target_dependencies(heartbeat_publisher rclcpp rcl_interfaces std_msgs)
add_executable(tf_inspector_cpp src/tf_inspector.cpp)
# 仅给查询工具引入 TF2 头文件与链接库，心跳目标维持原依赖。
ament_target_dependencies(tf_inspector_cpp rclcpp rcl_interfaces geometry_msgs tf2 tf2_ros)
# ros2 run 在包名对应的 lib 子目录中查找可执行文件。
add_executable(robot_state_monitor src/robot_state_monitor.cpp src/state_checks.cpp)
ament_target_dependencies(robot_state_monitor rclcpp rcl_interfaces std_msgs diagnostic_msgs
  sensor_msgs nav_msgs rosgraph_msgs urdf)
install(TARGETS robot_state_monitor heartbeat_publisher tf_inspector_cpp DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_monitor test/test_monitor.cpp src/state_checks.cpp)
  target_include_directories(test_monitor PRIVATE src)
  ament_target_dependencies(test_monitor sensor_msgs nav_msgs)
  ament_add_gtest(test_heartbeat_period test/test_heartbeat_period.cpp)
  target_include_directories(test_heartbeat_period PRIVATE src)
endif()

ament_package()
