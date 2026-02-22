cmake_minimum_required(VERSION 3.10)
project(interceptor_vision)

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
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)

# ── Include directories ──────────────────────────────────────────────────────
include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
)

# ── Vision Node (Python) ─────────────────────────────────────────────────────
install(PROGRAMS
  scripts/vision_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME vision_node
)

# ── Vision Node (C++ - commented out due to OpenCV 4.5.4 YOLOv8 ONNX crash) ──
# add_executable(vision_node 
#   src/vision_node.cpp
#   src/yolo_detector.cpp
# )
# 
# ament_target_dependencies(vision_node
#   rclcpp
#   std_msgs
#   sensor_msgs
#   geometry_msgs
#   cv_bridge
#   image_transport
# )
# 
# target_link_libraries(vision_node ${OpenCV_LIBRARIES})
# 
# install(TARGETS
#   vision_node
#   DESTINATION lib/${PROJECT_NAME}
# )

# ── Install config / launch / models ─────────────────────────────────────────
install(DIRECTORY config/  DESTINATION share/${PROJECT_NAME}/config  OPTIONAL)
install(DIRECTORY launch/  DESTINATION share/${PROJECT_NAME}/launch  OPTIONAL)
install(DIRECTORY models/  DESTINATION share/${PROJECT_NAME}/models  OPTIONAL)
install(DIRECTORY include/ DESTINATION include/ OPTIONAL)

# ── Testing ──────────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
