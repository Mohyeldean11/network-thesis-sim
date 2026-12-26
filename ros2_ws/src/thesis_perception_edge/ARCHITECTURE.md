# `thesis_perception_edge`

## Role

Provides the edge-side `RunPerception` action server. The server accepts goals whose `target_execution` is `EDGE`, converts the goal image to BGR with `cv_bridge`, runs the shared OpenCV algorithm, and returns timing and edge statistics.

## C++ files

- `src/main.cpp`: ROS lifecycle and spin entry point for `PerceptionEdgeNode`.
- `src/perception_edge_node.cpp`: creates the `run_perception` action server, validates target mode, rejects cancellation, and executes each accepted goal in a detached worker thread. It measures conversion and total action time, fills the result, and aborts with an error message for conversion or processing exceptions.
- `../perception_algorithm/src/opencv_perception.cpp`: compiled into this node by CMake; implements the shared image pipeline described in the `perception_algorithm` folder documentation.

## Build and contract

CMake builds `perception_edge_node` and compiles the shared algorithm source directly into it. The action type is supplied by `thesis_interfaces`. The server uses action name `run_perception`; deployment must ensure local and edge servers are placed in namespaces or otherwise configured so their action names do not collide. The detached worker design and rejected cancellation behavior are part of the current implementation.
