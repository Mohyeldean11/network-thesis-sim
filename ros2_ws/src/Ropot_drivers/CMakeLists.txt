cmake_minimum_required(VERSION 3.16)

project(raspbot_drivers)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(robot_hardware_test
    src/main.cpp
    src/i2c_controller.cpp
    src/motor_controller.cpp
    src/servo_controller.cpp
    src/ultrasonic_controller.cpp
)

target_include_directories(robot_hardware_test
    PRIVATE
    include
)

target_link_libraries(robot_hardware_test
    PRIVATE
    pthread
)

target_compile_options(robot_hardware_test
    PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)