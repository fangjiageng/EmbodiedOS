cmake_minimum_required(VERSION 3.16)
project(embodied_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/observation_bag.py DESTINATION lib/${PROJECT_NAME} RENAME observation_bag)
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(pick test/test_pick.py TIMEOUT 90
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=OFF ROS_DOMAIN_ID=100)
  ament_add_pytest_test(planned_path test/test_planned_path.py TIMEOUT 90)
  ament_add_pytest_test(moveit test/test_moveit.py TIMEOUT 330)
  ament_add_pytest_test(scene_geometry test/test_scene_geometry.py TIMEOUT 90
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=OFF ROS_DOMAIN_ID=100)
  ament_add_pytest_test(planning_scene test/test_planning_scene.py TIMEOUT 330
    ENV EMBODIED_SCENE_EXECUTE=1)
  set_tests_properties(planning_scene PROPERTIES DEPENDS "moveit;scene_geometry" RUN_SERIAL TRUE)
  set_tests_properties(moveit PROPERTIES DEPENDS planned_path RUN_SERIAL TRUE)
  ament_add_pytest_test(arm_geometry test/test_arm_geometry.py TIMEOUT 90)
  ament_add_pytest_test(arm_lab test/test_arm_lab.py TIMEOUT 420)
  set_tests_properties(arm_lab PROPERTIES DEPENDS arm_geometry RUN_SERIAL TRUE)
  ament_add_pytest_test(sensor_scenes test/test_scenes.py TIMEOUT 540)
endif()
ament_package()
