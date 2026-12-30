
#include "./../include/Motor_controller.hpp"
#include "./../include/servo_controller.hpp"
#include "./../include/ultrasonic_controller.hpp"

#include <iostream>
#include <thread>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <stdexcept>
#include <memory>

// ==================================================
// GLOBAL STOP FLAG
// ==================================================

volatile std::sig_atomic_t stop_requested = 0;

void signalHandler(int signal)
{
    if (signal == SIGINT || signal == SIGTERM)
    {
        stop_requested = 1;
    }
}

using namespace std::chrono_literals;

// ==================================================
// TEST CONFIGURATION
// ==================================================

constexpr double ROTATION_MS_PER_DEGREE = 20.0;

// Start with low motor speed.
constexpr MotorSpeed TEST_SPEED = MotorSpeed::_25PERC;

// Ultrasonic obstacle detection threshold.
constexpr std::uint16_t OBSTACLE_DISTANCE_CM = 10;

// Camera horizontal servo configuration.
constexpr std::uint8_t CAMERA_SCAN_STEP = 5;
constexpr std::uint8_t CAMERA_CENTER = 90;
constexpr std::uint8_t CAMERA_MIN_ANGLE = 30;
constexpr std::uint8_t CAMERA_MAX_ANGLE = 150;
<<<<<<< HEAD:ros2_ws/src/Ropot_drivers/src/main_test.cpp

// Camera settling time.
constexpr auto CAMERA_SETTLE_TIME = std::chrono::milliseconds(100);
=======
>>>>>>> 0aee1b6 (adding the robot driver dtests and updates):ros2_ws/src/Ropot_drivers/main.cpp

constexpr auto CAMERA_SETTLE_TIME = std::chrono::milliseconds(100);
// Ultrasonic polling interval.
constexpr auto SENSOR_POLL_INTERVAL = 50ms;

// Short movement duration.
constexpr auto SHORT_MOVEMENT_DURATION = 1000ms;

// ==================================================
// CAMERA SCANNING
// ==================================================

void ScanCamera(ServoController& servo)
{
    // Scan from center towards the right.
<<<<<<< HEAD:ros2_ws/src/Ropot_drivers/src/main_test.cpp
    for (std::uint8_t angle = CAMERA_CENTER; angle <= CAMERA_MAX_ANGLE; angle += CAMERA_SCAN_STEP)
=======
    for (std::uint8_t angle = CAMERA_CENTER;
         angle <= CAMERA_MAX_ANGLE;
         angle += CAMERA_SCAN_STEP)
>>>>>>> 0aee1b6 (adding the robot driver dtests and updates):ros2_ws/src/Ropot_drivers/main.cpp
    {
        servo.Set_HorizontalServo_Angle(angle);
        std::this_thread::sleep_for(CAMERA_SETTLE_TIME);
    }

    // Scan from right towards the left.
<<<<<<< HEAD:ros2_ws/src/Ropot_drivers/src/main_test.cpp
    for (int angle = CAMERA_MAX_ANGLE; angle >= CAMERA_MIN_ANGLE; angle -= CAMERA_SCAN_STEP)
    {
        servo.Set_HorizontalServo_Angle(static_cast<std::uint8_t>(angle));
=======
    for (int angle = CAMERA_MAX_ANGLE;
         angle >= CAMERA_MIN_ANGLE;
         angle -= CAMERA_SCAN_STEP)
    {
        servo.Set_HorizontalServo_Angle(
            static_cast<std::uint8_t>(angle));
>>>>>>> 0aee1b6 (adding the robot driver dtests and updates):ros2_ws/src/Ropot_drivers/main.cpp

        std::this_thread::sleep_for(CAMERA_SETTLE_TIME);
    }

    // Return to the center.
    servo.Set_HorizontalServo_Angle(CAMERA_CENTER);
    std::this_thread::sleep_for(CAMERA_SETTLE_TIME);
}

// ==================================================
// ROBOT ROTATION
// ==================================================

void RotateRobot(MotorController & motor,CAR_ANGLE angle,RotationDirection direction)
{
    if (stop_requested)
        return;

    std::cout << "\n[MOTOR] Rotating "
              << static_cast<int>(angle)
              << " degrees ";

    if (direction == RotationDirection::CLOCKWISE)
    {
        std::cout << "CLOCKWISE.\n";
    }
    else
    {
        std::cout << "COUNTERCLOCKWISE.\n";
    }

    motor.rotate_Car(
        angle,
        direction,
        TEST_SPEED,
        ROTATION_MS_PER_DEGREE
    );

    std::cout << "[MOTOR] Rotation completed.\n";
}

// ==================================================
// ULTRASONIC SENSOR
// ==================================================

bool ObstacleDetected(UltrasonicController & ultrasonic)
{
    const std::uint16_t distance =ultrasonic.Read_Distance_cm();

    std::cout << "[ULTRASONIC] Distance: "<< distance << " cm\n";

    // Zero is treated as an invalid reading.
    if (distance == 0)
    {
        return false;
    }

    return distance <= OBSTACLE_DISTANCE_CM;
}

// ==================================================
// MOVE FORWARD UNTIL OBSTACLE
// ==================================================

bool MoveUntilObstacle(MotorController & motor,UltrasonicController & ultrasonic)
{
    std::cout << "\n[TASK] Moving forward...\n";

    // Check the path before starting.
    if (ObstacleDetected(ultrasonic))
    {
        std::cout << "[TASK] Obstacle already detected.\n";
        motor.Stop_car();
        return true;
    }

    motor.Move_car_forward(TEST_SPEED);

    while (!stop_requested)
    {
        std::this_thread::sleep_for(SENSOR_POLL_INTERVAL);

        if (ObstacleDetected(ultrasonic))
        {
            motor.Stop_car();

            std::cout << "\n[TASK] Obstacle detected!\n";

            return true;
        }
    }

    motor.Stop_car();

    return false;
}

// ==================================================
// SHORT FORWARD MOVEMENT
// ==================================================

void MoveForwardFor(MotorController & motor,UltrasonicController & ultrasonic,std::chrono::milliseconds duration)
{
    std::cout << "\n[TASK] Short forward movement...\n";

    const auto start = std::chrono::steady_clock::now();

    if (ObstacleDetected(ultrasonic))
    {
        std::cout << "[TASK] Obstacle already detected.\n";
        return;
    }

    motor.Move_car_forward(TEST_SPEED);

    while (!stop_requested &&
           std::chrono::steady_clock::now() - start < duration)
    {
        std::this_thread::sleep_for(SENSOR_POLL_INTERVAL);

        if (ObstacleDetected(ultrasonic))
        {
            std::cout << "[SAFETY] Obstacle detected during movement.\n";
            break;
        }
    }

    motor.Stop_car();

    std::cout << "[TASK] Forward movement completed.\n";
}

// ==================================================
// MAIN
// ==================================================

int main()
{
    std::signal(SIGINT, signalHandler);
    std::signal(SIGTERM, signalHandler);

    // Keep the motor object accessible for shutdown.
    std::unique_ptr<MotorController> motor;

    try
    {
        std::cout << "\n====================================\n";
        std::cout << "       RASPBOT HARDWARE TEST        \n";
        std::cout << "====================================\n";

        // --------------------------------------------------
        // INITIALIZE HARDWARE
        // --------------------------------------------------

        motor = std::make_unique<MotorController>();

        ServoController servo;
        UltrasonicController ultrasonic;

        std::cout << "\n[INIT] Hardware initialized.\n";

        motor->Stop_car();

        // Establish camera center.
        servo.Set_HorizontalServo_Angle(CAMERA_CENTER);

        std::this_thread::sleep_for(500ms);

        // --------------------------------------------------
        // INITIAL ROTATION SEQUENCE
        // --------------------------------------------------

        std::cout << "\n[TASK] Initial rotation sequence.\n";

        // Scan before the first rotation.
        ScanCamera(servo);

        if (stop_requested)
            throw std::runtime_error("Stop requested");

        // First 360-degree rotation.
        RotateRobot(*motor,CAR_ANGLE::ANGLE360,RotationDirection::CLOCKWISE
        );

        if (stop_requested)
            throw std::runtime_error("Stop requested");

        // Scan before the second rotation.
        ScanCamera(servo);

        if (stop_requested)
            throw std::runtime_error("Stop requested");

        // Second 360-degree rotation.
        RotateRobot( *motor, CAR_ANGLE::ANGLE360, RotationDirection::CLOCKWISE
        );

        // --------------------------------------------------
        // FIRST OBSTACLE
        // --------------------------------------------------

        if (!MoveUntilObstacle(*motor, ultrasonic))
            throw std::runtime_error("Stop requested");

        ScanCamera(servo);

        if (stop_requested)
            throw std::runtime_error("Stop requested");

        // Rotate right by 90 degrees.
        RotateRobot(*motor,CAR_ANGLE::ANGLE90,RotationDirection::CLOCKWISE);

        // --------------------------------------------------
        // SECOND OBSTACLE
        // --------------------------------------------------

        if (!MoveUntilObstacle(*motor, ultrasonic))
            throw std::runtime_error("Stop requested");

        ScanCamera(servo);

        if (stop_requested)
            throw std::runtime_error("Stop requested");

        // Rotate left by 180 degrees.
        RotateRobot( *motor, CAR_ANGLE::ANGLE180, RotationDirection::COUNTERCLOCKWISE
        );

        // --------------------------------------------------
        // SHORT FORWARD MOVEMENT
        // --------------------------------------------------

        MoveForwardFor( *motor, ultrasonic, SHORT_MOVEMENT_DURATION
        );

        if (stop_requested)
            throw std::runtime_error("Stop requested");

        // Scan before the next rotation.
        ScanCamera(servo);

        if (stop_requested)
            throw std::runtime_error("Stop requested");

        // Rotate right by another 90 degrees.
        RotateRobot( *motor, CAR_ANGLE::ANGLE90, RotationDirection::CLOCKWISE
        );

        // --------------------------------------------------
        // CONTINUOUS NAVIGATION TEST
        // --------------------------------------------------

        std::cout << "\n[TASK] Entering continuous navigation test.\n";
        std::cout << "[TASK] Press Ctrl+C to stop.\n";

        while (!stop_requested)
        {
            if (MoveUntilObstacle(*motor, ultrasonic))
            {
                if (stop_requested)
                    break;

                ScanCamera(servo);

                if (stop_requested)
                    break;

                RotateRobot(
                    *motor,
                    CAR_ANGLE::ANGLE90,
                    RotationDirection::CLOCKWISE
                );
            }
        }
    }
    catch (const std::exception & e)
    {
        std::cerr << "\n[ERROR] " << e.what() << '\n';
    }

    // ==================================================
    // SHUTDOWN
    // ==================================================

    std::cout << "\n[SHUTDOWN] Stopping robot...\n";

    if (motor)
    {
        try
        {
            motor->Stop_car();
        }
        catch (const std::exception & e)
        {
            std::cerr << "[SHUTDOWN ERROR] " << e.what() << '\n';
        }
    }

    std::cout << "[SHUTDOWN] Test finished.\n";

    return 0;
}
