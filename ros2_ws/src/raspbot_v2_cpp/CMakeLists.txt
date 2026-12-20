cmake_minimum_required(VERSION 3.16)
project(raspbot_v2_cpp LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(raspbot_driver src/raspbot_driver.cpp)
target_include_directories(raspbot_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(raspbot_driver PRIVATE -Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(raspbot_mission_controller src/mission_controller_node.cpp)
target_include_directories(raspbot_mission_controller PRIVATE include)
target_link_libraries(raspbot_mission_controller raspbot_driver)
ament_target_dependencies(raspbot_mission_controller rclcpp std_msgs)
target_compile_options(raspbot_mission_controller PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS raspbot_driver raspbot_mission_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(raspbot_driver)
ament_package()
