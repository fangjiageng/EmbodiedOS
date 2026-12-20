cmake_minimum_required(VERSION 3.16)
project(embodied_simulation)
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config worlds DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/robot_spawn.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(worlds test/test_worlds.py TIMEOUT 60)
  ament_add_pytest_test(simulation test/test_simulation.py TIMEOUT 330)
  set_tests_properties(simulation PROPERTIES DEPENDS worlds RUN_SERIAL TRUE)
  ament_add_pytest_test(control test/test_control.py TIMEOUT 480)
  set_tests_properties(control PROPERTIES DEPENDS simulation RUN_SERIAL TRUE)
  ament_add_pytest_test(monitoring test/test_monitoring_sim.py TIMEOUT 480)
  set_tests_properties(monitoring PROPERTIES DEPENDS control RUN_SERIAL TRUE)
endif()
ament_package()
