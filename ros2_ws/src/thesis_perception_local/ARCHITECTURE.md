# `thesis_perception_local`

## Role

Provides the robot/local `RunPerception` action server. It accepts goals marked `LOCAL`, converts the image using `cv_bridge`, executes the shared OpenCV pipeline and returns its measurements.

## C++ files

- `src/main.cpp`: initializes ROS, spins `PerceptionLocalNode`, and shuts ROS down.
- `src/perception_local_node.cpp`: creates the `run_perception` action server; rejects goals targeted elsewhere and rejects cancellation; launches accepted goal execution on a detached thread; records conversion, algorithm, and total elapsed times; succeeds with dimensions, edge count and density or aborts with an exception message.
- `../perception_algorithm/src/opencv_perception.cpp`: shared image-processing implementation compiled into this executable by CMake.

## Build and contract

The target depends on `thesis_interfaces`, `rclcpp_action`, `cv_bridge`, and OpenCV. Its action name matches the edge server's name, so multi-host deployment must use ROS namespaces/remapping to avoid naming collisions. CMake builds this server, not a separate algorithm library. Goals are not serialized by an explicit busy guard in the current active source.
