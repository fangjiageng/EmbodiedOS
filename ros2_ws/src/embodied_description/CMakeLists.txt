cmake_minimum_required(VERSION 3.16)
project(embodied_description LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

# launch 通过 ament 索引定位这些资源，普通安装和符号链接安装都适用。
install(DIRECTORY urdf launch rviz DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(description test/test_description.py TIMEOUT 30)
  ament_add_pytest_test(display_launch test/test_display_launch.py TIMEOUT 60)
  ament_add_pytest_test(tf_integration test/test_tf_integration.py TIMEOUT 150)
endif()

ament_package()
