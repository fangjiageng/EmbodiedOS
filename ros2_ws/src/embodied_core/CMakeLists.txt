cmake_minimum_required(VERSION 3.16)
project(embodied_core LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_executable(heartbeat_publisher src/heartbeat_publisher.cpp)
ament_target_dependencies(heartbeat_publisher rclcpp rcl_interfaces std_msgs)
# ros2 run 在包名对应的 lib 子目录中查找可执行文件。
install(TARGETS heartbeat_publisher DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_heartbeat_period test/test_heartbeat_period.cpp)
  target_include_directories(test_heartbeat_period PRIVATE src)
endif()

ament_package()
