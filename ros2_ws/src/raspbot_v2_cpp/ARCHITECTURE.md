# `raspbot_v2_cpp`

## Role

Independent ROS 2 package containing a Linux I2C driver for the Yahboom Raspbot V2 expansion board and an A-to-B-to-A mission controller. It is separate from the network placement/perception experiment pipeline. The existing package `README.md` contains protocol, build, hardware and calibration details.

## C++ files

- `src/raspbot_driver.cpp`: opens/configures the I2C device, serializes register operations under a mutex, writes motor/servo/buzzer/ultrasonic commands, reads infrared/ultrasonic values, and records errors. It uses Linux `i2c-dev`/`I2C_RDWR` APIs.
- `src/mission_controller_node.cpp`: implements a ROS state machine driven by marker and extracted-information `std_msgs/String` topics. It accepts A/B markers at the appropriate mission states, applies configured four-motor patterns, stops at B/A, stores received information in CSV, rotates at B, and applies drive/information timeouts. Fault handling attempts to stop motors. Its `main` is in the same file.

## Configuration and integration

`config/mission.yaml` provides I2C address/device, topic names, output path, timing and motor patterns. Movement defaults off and motor arrays are zero placeholders. Perception marker/OCR adapters are not implemented by this package; an external publisher must provide the documented strings.
