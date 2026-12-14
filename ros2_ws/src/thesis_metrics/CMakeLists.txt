cmake_minimum_required(VERSION 3.8)
project(thesis_metrics)

# C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Compiler warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ROS 2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(thesis_interfaces REQUIRED)
find_package(Threads REQUIRED)

# --------------------------------------------------
# 1. METRICS ALGORITHM LIBRARY (PURE C++)
# --------------------------------------------------

add_library(metrics_algorithm STATIC
  ${CMAKE_CURRENT_SOURCE_DIR}/../metrics_algorithm/src/metrics_calc_algo.cpp
)

target_include_directories(metrics_algorithm PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/../metrics_algorithm/include
)

# --------------------------------------------------
# 2. METRICS ROS 2 NODE
# --------------------------------------------------

add_executable(thesis_metrics_node
  src/main.cpp
  src/metrics_node.cpp
  src/csv_writer.cpp
)

target_include_directories(thesis_metrics_node PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(thesis_metrics_node
  rclcpp
  thesis_interfaces
)

target_link_libraries(thesis_metrics_node
  metrics_algorithm
  Threads::Threads
)

# --------------------------------------------------
# 3. INSTALLATION
# --------------------------------------------------

install(TARGETS
  thesis_metrics_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

# --------------------------------------------------
# 4. TESTING
# --------------------------------------------------

# if(BUILD_TESTING)
#   find_package(ament_lint_auto REQUIRED)
#   find_package(ament_cmake_gtest REQUIRED)

#   set(ament_cmake_copyright_FOUND TRUE)
#   set(ament_cmake_cpplint_FOUND TRUE)

#   ament_lint_auto_find_test_dependencies()

#   ament_add_gtest(test_metrics_calculator test/test_metrics_calculator.cpp)
#   target_link_libraries(test_metrics_calculator metrics_algorithm)

#   ament_add_gtest(test_csv_writer test/test_csv_writer.cpp src/csv_writer.cpp)
#   target_include_directories(test_csv_writer PRIVATE include)
#   target_link_libraries(test_csv_writer metrics_algorithm)
# endif()

ament_package()
