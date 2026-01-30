cmake_minimum_required(VERSION 3.8)
project(cube_tester)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(cube_structure REQUIRED)
find_package(cube_algorithm REQUIRED)
find_package(rosidl_default_runtime REQUIRED)

add_executable(cube_tester_node
  src/main.cpp
  src/cube_tester.cpp
)

ament_target_dependencies(cube_tester_node
  rclcpp
  nlohmann_json
  cube_structure
  cube_algorithm
)

target_include_directories(cube_tester_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(cube_tester_node cube_structure::cube_structure)

install(TARGETS
  cube_tester_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install the failed_cubes directory
install(DIRECTORY failed_cubes
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
