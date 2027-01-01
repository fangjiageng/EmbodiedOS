cmake_minimum_required(VERSION 3.16)
project(embodied_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotState.msg"
  "srv/GetRobotStatus.srv"
  "srv/ManageScene.srv"
  "action/MoveToPreset.action"
  "action/SetGripperWidth.action"
  "action/PlanArm.action"
  "action/ExecutePlan.action"
  "action/PickAndPlace.action"
  DEPENDENCIES geometry_msgs action_msgs builtin_interfaces std_msgs sensor_msgs nav_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
