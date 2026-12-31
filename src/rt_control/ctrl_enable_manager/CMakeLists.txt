cmake_minimum_required(VERSION 3.8)
project(ctrl_enable_manager)
# Uniform warnings for all owned targets, including ament test targets.
add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)


find_package(ament_cmake REQUIRED)
find_package(infra_shm_ring REQUIRED)
find_package(control_msgs REQUIRED)
find_package(controller_interface REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces_qos REQUIRED)
find_package(robot_rt_control_interfaces REQUIRED)
find_package(robot_system_interfaces REQUIRED)
find_package(hw_semantic_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rt_control_interfaces REQUIRED)
find_package(std_srvs REQUIRED)

add_library(enable_manager_controller SHARED
  src/enable_manager_controller.cpp
  src/enable_manager_configure.cpp
  src/enable_manager_mode_switch.cpp
  src/enable_manager_drive_modes.cpp
  src/enable_manager_emergency_stop.cpp
  src/enable_manager_soft_stop.cpp
  src/soft_stop_core.cpp
  src/enable_manager_services.cpp
  src/enable_manager_motion_groups.cpp
  src/handshake_device.cpp
)
target_compile_features(enable_manager_controller PUBLIC cxx_std_17)
target_compile_options(enable_manager_controller PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
target_include_directories(enable_manager_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(enable_manager_controller
  control_msgs
  controller_interface
  controller_manager_msgs
  diagnostic_msgs
  diagnostic_updater
  infra_shm_ring
  pluginlib
  rclcpp
  robot_interfaces_qos
  robot_rt_control_interfaces
  robot_system_interfaces
  hw_semantic_components
  std_msgs
  rt_control_interfaces
  std_srvs
)

pluginlib_export_plugin_description_file(
  controller_interface enable_manager_plugins.xml
)

install(TARGETS enable_manager_controller
  EXPORT export_enable_manager_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
# Keep controller YAML inside the package share in symlink builds.
install(DIRECTORY config DESTINATION share/${PROJECT_NAME} FILES_MATCHING PATTERN "*.yaml")
install(DIRECTORY schema DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.schema.json")
install(FILES enable_manager_plugins.xml DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_enable_manager_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(
  control_msgs controller_interface controller_manager_msgs diagnostic_msgs infra_shm_ring lifecycle_msgs
  pluginlib rclcpp robot_interfaces_qos robot_rt_control_interfaces robot_system_interfaces
  hw_semantic_components
  std_msgs
  rt_control_interfaces
  std_srvs
)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(hardware_interface REQUIRED)

  ament_add_gmock(test_enable_manager_state_machine
    test/test_enable_manager_state_machine.cpp
  )
  target_compile_features(test_enable_manager_state_machine PUBLIC cxx_std_17)
  target_include_directories(test_enable_manager_state_machine PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_link_libraries(test_enable_manager_state_machine
    enable_manager_controller
  )
  ament_target_dependencies(test_enable_manager_state_machine
    control_msgs
    controller_interface
    controller_manager_msgs
    diagnostic_msgs
    hardware_interface
    rclcpp
    robot_interfaces_qos
    robot_rt_control_interfaces
    robot_system_interfaces
    hw_semantic_components
  )

  ament_add_gmock(test_soft_stop_core
    test/test_soft_stop_core.cpp
  )
  target_compile_features(test_soft_stop_core PUBLIC cxx_std_17)
  target_link_libraries(test_soft_stop_core
    enable_manager_controller
  )

  ament_add_gmock(test_handshake_devices test/test_handshake_devices.cpp)
  target_compile_features(test_handshake_devices PUBLIC cxx_std_17)
  target_link_libraries(test_handshake_devices enable_manager_controller)
  ament_target_dependencies(test_handshake_devices hardware_interface rclcpp robot_interfaces_qos)

  ament_add_gmock(test_drive_mode_switch test/test_drive_mode_switch.cpp)
  target_compile_features(test_drive_mode_switch PUBLIC cxx_std_17)
  target_link_libraries(test_drive_mode_switch enable_manager_controller)
  ament_target_dependencies(test_drive_mode_switch
    control_msgs controller_manager_msgs hardware_interface rclcpp robot_rt_control_interfaces
    robot_system_interfaces)

  ament_add_gmock(test_motion_groups test/test_motion_groups.cpp)
  target_compile_features(test_motion_groups PUBLIC cxx_std_17)
  target_link_libraries(test_motion_groups enable_manager_controller)
  ament_target_dependencies(test_motion_groups
    control_msgs controller_manager_msgs hardware_interface rclcpp robot_rt_control_interfaces
    robot_system_interfaces)

  ament_add_gmock(test_soft_stop test/test_soft_stop.cpp)
  target_compile_features(test_soft_stop PUBLIC cxx_std_17)
  target_link_libraries(test_soft_stop enable_manager_controller)
  ament_target_dependencies(test_soft_stop
    control_msgs controller_manager_msgs hardware_interface rclcpp robot_rt_control_interfaces
    robot_system_interfaces rt_control_interfaces std_srvs)
endif()

ament_package()
