cmake_minimum_required(VERSION 3.8)
project(integ_composer)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

# Copy schemas even with --symlink-install: the resolver confines refs to installed files.
install(DIRECTORY schema DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.schema.json" PATTERN "README.md")
install(FILES integ_composer/renderer_contract.md
  DESTINATION share/${PROJECT_NAME}/integ_composer)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.yaml")
install(PROGRAMS scripts/validate_config_files.py scripts/compose_artifact
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  add_subdirectory(test)
endif()

ament_package()
