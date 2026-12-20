# Raspbot V2 native C++ driver and A-B-A mission controller

This ROS 2 `ament_cmake` package contains:

1. `raspbot_driver`: a small Linux `i2c-dev` C++ driver for the Yahboom Raspbot V2 expansion-board coprocessor.
2. `raspbot_mission_controller`: a ROS 2 mission state machine for **recognize A -> drive until B is recognized -> stop -> receive/save information -> rotate -> drive until A is recognized -> stop**.

The implementation is based on the supplied four-page document, *Main control board and expansion board i2c protocol.pdf*.

## Protocol implemented from the document

- 7-bit I2C address: `0x2B`
- Motor register: `0x01`; payload `[motor_id, direction, speed]`
- Motor IDs: `0=L1`, `1=L2`, `2=R1`, `3=R2`
- Direction: `0=forward`, `1=backward`; speed `0..255`
- Servo register: `0x02`; payload `[servo_id, angle]`, servo IDs `1..2`, angle `0..180`
- Buzzer register: `0x06`; payload `[0|1]`
- Ultrasonic enable register: `0x07`; payload `[0|1]`
- Infrared sensor read register: `0x0A`
- Ultrasonic low/high read registers: `0x1A` / `0x1B`; distance mm is `(high << 8) | low`

Other RGB registers are listed in the protocol but are not needed by the first mission and are not implemented yet.

## Important protocol assumptions to verify on the physical board

The document defines register numbers and payloads, but does **not** fully define the I2C bus transaction waveform for reads. The driver uses a combined register-pointer write + repeated-start read (`I2C_RDWR`). Verify this against the board before relying on sensor reads.

The document says each motor is controlled individually. It does not specify the four-wheel Mecanum direction combinations, wheel calibration, acceleration profile, braking/coasting behavior, or whether speed zero is a safe stop. `stopAllMotors()` sends speed zero to all four motor IDs; validate this with the robot lifted securely and wheels clear of the floor before a ground test.

The supplied protocol does not document wheel encoders, odometry, or an IMU. The first mission therefore uses configurable open-loop motor patterns and visual marker detections as stop conditions. This is a prototype task controller, not a safety-rated navigation system.

## ROS interface contract

The mission node intentionally uses standard `std_msgs/msg/String` interfaces so it can be connected to the existing perception system without introducing custom message packages.

| Topic | Direction | Payload |
|---|---|---|
| `/perception/recognized_marker` | Subscribe | Exactly `A` or `B` |
| `/perception/extracted_information` | Subscribe | Extracted text/identifier at B |
| `/mission/state` | Publish | State name |
| `/mission/result` | Publish | Completion or fault status |

The perception pipeline must publish the marker and extracted information. This package does not implement camera acquisition, marker detection, OCR, or an adapter for your existing perception node because those interfaces/code have not yet been provided. The mission controller does not care whether perception runs locally or on the edge.

## Build (ROS 2 Jazzy environment)

This is an `ament_cmake` package. Build it in a ROS 2 Jazzy environment with Linux I2C headers available:

```bash
sudo apt update
sudo apt install -y build-essential cmake i2c-tools libi2c-dev
# In a ROS 2 Jazzy environment:
source /opt/ros/jazzy/setup.bash
mkdir -p ~/thesis_ws/src
cp -r raspbot_v2_cpp ~/thesis_ws/src/
cd ~/thesis_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select raspbot_v2_cpp
source install/setup.bash
```

Note: the user's current OS was reported as Debian 13 (Trixie), with no ROS installation detected. ROS 2 Jazzy binary support on this OS/architecture must be resolved separately; this package does not install ROS or make Debian Trixie a supported Jazzy target.

## Hardware access

Enable I2C using the Raspberry Pi OS configuration for your board, verify `/dev/i2c-1`, and add the user to the `i2c` group if present:

```bash
sudo usermod -aG i2c "$USER"
# Log out and back in for group membership to apply.
sudo i2cdetect -y 1
```

The expected device address from the supplied protocol is `2b`. Do not run `i2cdetect` while another program is actively communicating with the board.

## Configure movement only after calibration

Edit `config/mission.yaml`. The arrays are ordered `[L1, L2, R1, R2]`. Do not guess the directions. First test one motor at a time with the chassis securely supported, verify direction and speed, determine the forward/rotation patterns, and validate speed-zero stopping. Only then set `movement_enabled: true` and fill in the three patterns.

- `to_b`: motor pattern for travel from A toward B.
- `rotate_at_b`: motor pattern for an in-place turn at B.
- `to_a`: motor pattern for travel from B toward A after the rotation.
- `rotation_duration_ms`: open-loop duration of the rotation pattern.

The node stops and enters `FAULT` if a drive timeout occurs, if extracted information is not received before its timeout, or if a motor command fails. It attempts to stop all four motors on fault and shutdown. A software stop is not a substitute for the robot's physical emergency stop or safe test procedure.

## Run

```bash
ros2 run raspbot_v2_cpp raspbot_mission_controller --ros-args --params-file \
  $(ros2 pkg prefix raspbot_v2_cpp)/share/raspbot_v2_cpp/config/mission.yaml
```

The `result_file` parameter is a literal filesystem path. Replace `~/...` with an absolute path because ROS parameters do not expand shell `~` automatically. Example: `/home/<user>/raspbot_results/mission_results.csv`.

## First validation sequence

1. Confirm the I2C device is present at `0x2B`.
2. Test `open()` and read-only sensor access before motor tests.
3. With the robot securely lifted, test one motor at low speed, then send speed zero and verify the wheel stops.
4. Determine the physical direction of all four motors and document the wheel mapping.
5. Calibrate straight travel and in-place rotation patterns at low speed.
6. Test marker topic input and information topic input with movement disabled.
7. Enable movement and perform a supervised, low-speed A-B-A run in a clear area with a physical emergency stop available.

## Known limitations / next integration work

- Camera and perception outputs are external topic inputs; connect the existing pipeline or write a small adapter.
- The node expects marker strings exactly `A` and `B`; normalize labels in the adapter.
- The node expects the information publisher to emit one non-empty message after B is reached.
- No odometry-based distance control is implemented because the supplied protocol does not document encoder feedback.
- No obstacle avoidance is implemented. Do not run autonomously around people or obstacles.
- I2C reads and motor behavior must be confirmed on the actual board before the mission is enabled.
