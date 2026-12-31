cmake_minimum_required(VERSION 3.8)
project(thesis_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/RunPerception.action"
  "msg/MetricEvent.msg"
  "msg/ResourceSnapshot.msg" 
  "msg/ColorDetection.msg"
  "srv/GetResourceSnapshot.srv"
  DEPENDENCIES
    action_msgs
    sensor_msgs
    builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()