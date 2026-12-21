
cmake_minimum_required(VERSION 3.8)
project(thesis_resource_gathering)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(thesis_interfaces REQUIRED)

add_executable(resource_gathering_node
  src/main.cpp
  src/resource_node.cpp
  ../resource_gathering_algorithm/src/resource_gathering.cpp
)

target_include_directories(resource_gathering_node PRIVATE
  include
  ../resource_gathering_algorithm/include
)

ament_target_dependencies(resource_gathering_node
  rclcpp
  thesis_interfaces
)

install(TARGETS
  resource_gathering_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
