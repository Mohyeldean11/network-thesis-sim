# `perception_algorithm`

## Role

Shared OpenCV image-processing implementation compiled directly into both perception action server executables. This source-only folder is not a standalone colcon package.

## C++ files

- `src/opencv_perception.cpp`: rejects empty images; resizes input to 640×480; converts BGR to grayscale; applies a 5×5 Gaussian blur; runs Canny edge detection with thresholds 50 and 150; returns edge dimensions, nonzero edge-pixel count, density percentage, processing time and a status message.

`include/perception_algorithm.hpp` defines the algorithm interface and `Perception_Result` data structure. `include/opencv_perception.hpp` declares `OpenCV_Perception`, the concrete Canny implementation. The ROS nodes own image transport/conversion and action timing; this algorithm measures only its image-processing body.
