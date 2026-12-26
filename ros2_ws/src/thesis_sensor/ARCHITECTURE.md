# `thesis_sensor`

## Role

Provides a synthetic camera publisher for exercising the perception pipeline without a physical camera.

## C++ files

- `src/camera_node.cpp`: defines and runs `CameraNode`; publishes `sensor_msgs/Image` on `/camera/image_raw` every second. Each 640×480 `rgb8` image contains a deterministic coordinate-based color pattern and camera frame/timestamp metadata.

## Build

The package has one executable and depends on `rclcpp` and `sensor_msgs`. It is a test input source, not a hardware camera driver. Its `rgb8` output is converted by the perception servers to BGR through `cv_bridge`.
