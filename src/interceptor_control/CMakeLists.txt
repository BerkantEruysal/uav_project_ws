cmake_minimum_required(VERSION 3.10)
project(interceptor_control)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── Find dependencies ────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# ── Include directories ──────────────────────────────────────────────────────
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

# ── Interceptor Control Node ─────────────────────────────────────────────────
add_executable(interceptor_control_node
  src/interceptor_control_node.cpp
)

ament_target_dependencies(interceptor_control_node
  rclcpp
  std_msgs
  geometry_msgs
  px4_msgs
)

target_link_libraries(interceptor_control_node
  Eigen3::Eigen
)

install(TARGETS interceptor_control_node
  DESTINATION lib/${PROJECT_NAME}
)

# ── Install config / launch / headers ────────────────────────────────────────
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch OPTIONAL)
install(DIRECTORY include/ DESTINATION include/)

# ── Testing ──────────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
