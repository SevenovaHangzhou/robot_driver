cmake_minimum_required(VERSION 3.8)
project(infra_triple_buffer)
add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)

find_package(ament_cmake REQUIRED)

add_library(infra_triple_buffer INTERFACE)
target_compile_features(infra_triple_buffer INTERFACE cxx_std_17)
target_include_directories(infra_triple_buffer INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(TARGETS infra_triple_buffer EXPORT export_infra_triple_buffer)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_infra_triple_buffer HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Threads REQUIRED)
  ament_add_gtest(test_triple_buffer test/test_triple_buffer.cpp)
  target_link_libraries(test_triple_buffer infra_triple_buffer Threads::Threads)
endif()

ament_package()
