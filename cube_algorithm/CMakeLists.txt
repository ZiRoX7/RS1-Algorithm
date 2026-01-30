cmake_minimum_required(VERSION 3.8)
project(cube_algorithm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Try to find cube_structure properly
find_package(cube_structure REQUIRED)

# Generate interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CubeFace.msg"
  "srv/SolveCube.srv"
)

# Create static library with solver sources (for testing)
add_library(cube_algorithm_lib STATIC
  src/cube_manager.cpp
  src/cube_cross_solver.cpp
  src/cube_first_layer_solver.cpp
  src/cube_second_layer_solver.cpp
  src/cube_oll_solver.cpp
  src/cube_third_layer_solver.cpp
  src/solver_utils.cpp
  src/pll_algorithms.cpp
  src/pll_recognizer.cpp
)

# Enable position-independent code for the static library
set_property(TARGET cube_algorithm_lib PROPERTY POSITION_INDEPENDENT_CODE ON)

target_include_directories(cube_algorithm_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(cube_algorithm_lib
  rclcpp
  nlohmann_json
  cube_structure
)

target_link_libraries(cube_algorithm_lib cube_structure::cube_structure)

# Link the generated interfaces to the library
rosidl_get_typesupport_target(cpp_typesupport_target_lib ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(cube_algorithm_lib "${cpp_typesupport_target_lib}")

add_executable(cube_manager_node
  src/main.cpp
)

# Link the executable to the algorithm library
target_link_libraries(cube_manager_node cube_algorithm_lib)

# Install the executable
install(TARGETS
  cube_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
