cmake_minimum_required(VERSION 3.16)
project(embodied_interfaces LANGUAGES NONE)

find_package(ament_cmake REQUIRED)
# 当前只注册包，Task 07 确定业务接口后再配置 rosidl。
ament_package()
