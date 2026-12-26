# `thesis_interfaces`

## Role

This is the ROS 2 interface package shared by the placement, perception, resource, and metrics nodes. It contains generated message, service, and action types; it has no C++ source files of its own.

## Interfaces

- `action/RunPerception.action`: goal carries `task_id`, an image, and `target_execution` (`LOCAL` or `EDGE`). The result carries success/status text, processing/conversion/total times, image dimensions, feature count, and edge density. Feedback carries task ID, status, and progress.
- `srv/GetResourceSnapshot.srv`: empty request and a `ResourceSnapshot` response. The service is used by placement to request a fresh view of robot/network/edge status.
- `msg/ResourceSnapshot.msg`: timestamp/header and robot, edge, and network metrics with availability and validity flags.
- `msg/MetricEvent.msg`: timestamped, correlated event/measurement schema. `experiment_id` and `request_id` group a run and a request; source, type, mode, image, optional metric fields, sequence and description support tracing and CSV persistence.

## Build

`CMakeLists.txt` invokes `rosidl_generate_interfaces` and exports the runtime interface dependency. Other packages include the generated headers and declare a dependency on this package. The definitions in this folder are the contract; message comments are descriptive and are not runtime validation.

## Build metadata note

`ResourceSnapshot.msg` refers to `std_msgs/Header`, but this package's current `CMakeLists.txt` and `package.xml` do not explicitly find or declare `std_msgs` for interface generation. Add the dependency in both places if the ROSIDL build reports an unresolved `std_msgs` type.
