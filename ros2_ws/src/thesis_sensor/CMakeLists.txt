cmake_minimum_required(VERSION 3.8)
project(thesis_sensor)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

find_package(OpenCV REQUIRED COMPONENTS
  core
  imgproc
  videoio
)

add_executable(camera_node
  src/main.cpp
  src/camera_node.cpp
)

target_include_directories(camera_node PRIVATE
  include
  ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(camera_node
  rclcpp
  sensor_msgs
)

target_link_libraries(camera_node
  ${OpenCV_LIBS}
)

target_compile_features(camera_node PUBLIC cxx_std_17)

install(TARGETS
  camera_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include/${PROJECT_NAME}
)

ament_package()
