cmake_minimum_required(VERSION 3.8)
project(integ_operator_web LANGUAGES C CXX)
add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(ctrl_swerve REQUIRED)

# Manual-driving planner for trajectory-mode chassis, loaded by chassis_teleop.py.
add_library(integ_operator_web_teleop SHARED src/chassis_teleop.cpp)
target_compile_features(integ_operator_web_teleop PRIVATE cxx_std_17)
target_compile_options(integ_operator_web_teleop PRIVATE $<$<CONFIG:>:-O2>)
target_include_directories(integ_operator_web_teleop PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)
target_link_libraries(integ_operator_web_teleop PUBLIC ctrl_swerve::swerve_math)
install(TARGETS integ_operator_web_teleop LIBRARY DESTINATION lib)

install(PROGRAMS scripts/integ_operator_web DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY web config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_chassis_teleop test/test_chassis_teleop.cpp TIMEOUT 300)
  target_link_libraries(test_chassis_teleop integ_operator_web_teleop)
  find_package(ament_cmake_pytest REQUIRED)
  foreach(test view_meshes console_runtime operation_results status_quality head_results protocol teleop config server launcher chassis_connection chassis_trajectory_teleop web_csp_markup
          arm_trajectory arm_console mixed_joint_limits arm_vacuum_control arm_vacuum_speed ros_vacuum arm_page arm_battery_keys arm_authority arm_idle standstill_group arm_ros_send arm_modes mode_service head_console head_page status_page)
    ament_add_pytest_test(test_${test} test/test_${test}.py TIMEOUT 60
      APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  endforeach()
  ament_add_pytest_test(test_command_publisher test/test_command_publisher.py TIMEOUT 60
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}"
    ENV "ROS_LOCALHOST_ONLY=1" "ROS_DOMAIN_ID=217")
  ament_add_pytest_test(test_status_feed_ros test/test_status_feed_ros.py TIMEOUT 60
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}"
    ENV "ROS_LOCALHOST_ONLY=1" "ROS_DOMAIN_ID=218")
  ament_add_pytest_test(test_soft_stop test/test_soft_stop.py TIMEOUT 60
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}"
    ENV "ROS_LOCALHOST_ONLY=1" "ROS_DOMAIN_ID=219")
endif()

ament_package()
