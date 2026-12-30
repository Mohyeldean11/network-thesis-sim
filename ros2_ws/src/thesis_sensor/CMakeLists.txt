
cmake_minimum_required(VERSION 3.8)
project(thesis_sensor)

# ROS 2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# OpenCV dependencies
find_package(OpenCV REQUIRED COMPONENTS
  core
  imgproc
  videoio
)

# Camera executable
add_executable(camera_node
  src/camera_node.cpp
)

# Include directories
target_include_directories(camera_node PRIVATE
  include
  ${OpenCV_INCLUDE_DIRS}
)

# ROS 2 dependencies
ament_target_dependencies(camera_node
  rclcpp
  sensor_msgs
)

# OpenCV libraries
target_link_libraries(camera_node
  ${OpenCV_LIBS}
)

# C++ standard
target_compile_features(camera_node PUBLIC cxx_std_17)

# Install executable
install(TARGETS
  camera_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install headers
install(DIRECTORY
  include/
  DESTINATION include/${PROJECT_NAME}
)

ament_package()
