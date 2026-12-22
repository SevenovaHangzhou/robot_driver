cmake_minimum_required(VERSION 3.16)
project(ctrl_whole_body_rolling)

add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)

find_package(ament_cmake REQUIRED)
find_package(robot_interfaces_qos REQUIRED)
find_package(hw_semantic_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(controller_interface REQUIRED)
find_package(control_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_motion_interfaces REQUIRED)
find_package(robot_navigation_interfaces REQUIRED)
find_package(robot_rt_control_interfaces REQUIRED)
find_package(robot_system_interfaces REQUIRED)
find_package(ctrl_rolling_trajectory REQUIRED)
find_package(ctrl_swerve REQUIRED)

add_library(whole_body_rolling_core SHARED
  src/rolling_authority.cpp
  src/whole_body_rolling_coordinator.cpp
  src/swerve_rolling_engine.cpp
  src/whole_body_rolling_execution.cpp
  src/whole_body_rolling_controller.cpp
  src/whole_body_rolling_transport.cpp
)
target_compile_features(whole_body_rolling_core PUBLIC cxx_std_17)
target_include_directories(whole_body_rolling_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(whole_body_rolling_core PUBLIC
  ctrl_rolling_trajectory::rolling_trajectory_core
  ctrl_swerve::swerve_controller
)
ament_target_dependencies(whole_body_rolling_core PUBLIC
  robot_interfaces_qos hw_semantic_components std_msgs sensor_msgs nav_msgs
  controller_interface control_msgs hardware_interface pluginlib rclcpp robot_motion_interfaces robot_navigation_interfaces robot_rt_control_interfaces robot_system_interfaces
)

ament_export_dependencies(ctrl_rolling_trajectory ctrl_swerve controller_interface control_msgs hardware_interface pluginlib
  robot_interfaces_qos hw_semantic_components std_msgs sensor_msgs nav_msgs rclcpp robot_motion_interfaces
  robot_navigation_interfaces robot_rt_control_interfaces robot_system_interfaces)
ament_export_targets(export_whole_body_rolling_core HAS_LIBRARY_TARGET)
pluginlib_export_plugin_description_file(controller_interface whole_body_rolling_plugins.xml)
install(
  TARGETS whole_body_rolling_core
  EXPORT export_whole_body_rolling_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES whole_body_rolling_plugins.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rolling_authority test/test_rolling_authority.cpp)
  target_link_libraries(test_rolling_authority whole_body_rolling_core)
  ament_add_gtest(test_whole_body_rolling_coordinator
    test/test_whole_body_rolling_coordinator.cpp
  )
  target_link_libraries(test_whole_body_rolling_coordinator whole_body_rolling_core)
  ament_add_gtest(test_upper_rolling_engine
    test/test_upper_rolling_engine.cpp
  )
  target_link_libraries(test_upper_rolling_engine whole_body_rolling_core)
  ament_add_gtest(test_swerve_rolling_engine
    test/test_swerve_rolling_engine.cpp
  )
  target_link_libraries(test_swerve_rolling_engine whole_body_rolling_core)
  ament_add_gtest(test_whole_body_rolling_execution
    test/test_whole_body_rolling_execution.cpp
  )
  target_link_libraries(test_whole_body_rolling_execution whole_body_rolling_core)
  ament_add_gtest(test_whole_body_rolling_controller
    test/test_whole_body_rolling_controller.cpp
  )
  target_link_libraries(test_whole_body_rolling_controller whole_body_rolling_core)
  ament_add_gtest(test_rolling_trajectory_admission
    test/test_rolling_trajectory_admission.cpp
  )
  target_link_libraries(test_rolling_trajectory_admission whole_body_rolling_core)
endif()

ament_package()
