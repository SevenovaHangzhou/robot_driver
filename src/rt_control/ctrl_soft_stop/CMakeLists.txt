cmake_minimum_required(VERSION 3.8)
project(ctrl_soft_stop LANGUAGES CXX)
# Uniform warnings for all owned targets, including ament test targets.
add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rt_control_interfaces REQUIRED)

add_library(ctrl_soft_stop SHARED src/soft_stop_follower.cpp)
target_compile_features(ctrl_soft_stop PUBLIC cxx_std_17)
target_include_directories(ctrl_soft_stop PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(ctrl_soft_stop PUBLIC rclcpp rclcpp_lifecycle rt_control_interfaces)

install(TARGETS ctrl_soft_stop
  EXPORT export_ctrl_soft_stop
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_ctrl_soft_stop HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_lifecycle rt_control_interfaces)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Own ROS domain: a latch must not reach the controllers under test in other packages.
  ament_add_gtest(test_soft_stop_follower test/test_soft_stop_follower.cpp
    ENV "ROS_DOMAIN_ID=214")
  target_link_libraries(test_soft_stop_follower ctrl_soft_stop)
endif()

ament_package()
