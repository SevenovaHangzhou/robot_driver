cmake_minimum_required(VERSION 3.8)
project(periph_plc_io)
# Uniform warnings for all owned targets, including ament test targets.
add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)

find_package(ament_cmake REQUIRED)
find_package(infra_modbus REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rt_control_interfaces REQUIRED)
find_package(robot_interfaces_qos REQUIRED)
find_package(robot_rt_control_interfaces REQUIRED)
find_package(robot_system_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(unique_identifier_msgs REQUIRED)

add_executable(plc_io_modbus_node src/node.cpp)
set_target_properties(plc_io_modbus_node PROPERTIES OUTPUT_NAME plc_io_modbus)
target_compile_features(plc_io_modbus_node PRIVATE cxx_std_17)
target_compile_options(plc_io_modbus_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(
  plc_io_modbus_node infra_modbus rclcpp rt_control_interfaces robot_interfaces_qos
  robot_rt_control_interfaces robot_system_interfaces sensor_msgs std_msgs std_srvs
  unique_identifier_msgs)
install(TARGETS plc_io_modbus_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_vacuum_node test/test_vacuum_node.py TIMEOUT 120)
  ament_add_pytest_test(test_battery_key_node test/test_battery_key_node.py TIMEOUT 120)
endif()

ament_package()
