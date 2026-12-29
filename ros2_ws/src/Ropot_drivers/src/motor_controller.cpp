#include "./../include/Motor_controller.hpp"
#include <vector>
#include <cstdint>
#include <chrono>
#include <thread>
#include <stdexcept>

void MotorController::Move_car_forward(const MotorSpeed speed)
{
    move_motor_forward(MotorID::FRONT_LEFT,speed);
    move_motor_forward(MotorID::FRONT_RIGHT,speed);
    move_motor_forward(MotorID::REAR_LEFT,speed);
    move_motor_forward(MotorID::REAR_RIGHT,speed);

}
void MotorController::Move_car_backward(const MotorSpeed speed)
{
    move_motor_backward(MotorID::FRONT_LEFT,speed);
    move_motor_backward(MotorID::FRONT_RIGHT,speed);
    move_motor_backward(MotorID::REAR_LEFT,speed);
    move_motor_backward(MotorID::REAR_RIGHT,speed);

}

void MotorController::Move_car_left(const MotorSpeed speed)
{
    move_motor_backward(MotorID::FRONT_LEFT,speed);
    move_motor_forward(MotorID::FRONT_RIGHT,speed);
    move_motor_forward(MotorID::REAR_LEFT,speed);
    move_motor_backward(MotorID::REAR_RIGHT,speed);
}

void MotorController::Move_car_right(const MotorSpeed speed)
{
    move_motor_forward(MotorID::FRONT_LEFT,speed);
    move_motor_backward(MotorID::FRONT_RIGHT,speed);
    move_motor_backward(MotorID::REAR_LEFT,speed);
    move_motor_forward(MotorID::REAR_RIGHT,speed);
}
void MotorController::rotate_Car(const CAR_ANGLE angle, const RotationDirection direction, const MotorSpeed speed, const double milliseconds_per_degree)
{
    const int degrees = static_cast<int>(angle);

    if (degrees < 0 || degrees > 360 ||  milliseconds_per_degree <= 0.0)
    {
        throw std::invalid_argument("Invalid rotation parameters");
    }

    if (degrees == 0)
    {
        return;
    }

    if (direction == RotationDirection::CLOCKWISE)
    {
        move_motor_forward(MotorID::FRONT_LEFT, speed);
        move_motor_forward(MotorID::REAR_LEFT, speed);

        move_motor_backward(MotorID::FRONT_RIGHT, speed);
        move_motor_backward(MotorID::REAR_RIGHT, speed);
    }
    else
    {
        move_motor_backward(MotorID::FRONT_LEFT, speed);
        move_motor_backward(MotorID::REAR_LEFT, speed);

        move_motor_forward(MotorID::FRONT_RIGHT, speed);
        move_motor_forward(MotorID::REAR_RIGHT, speed);
    }

    const auto duration = std::chrono::milliseconds{static_cast<long long>( degrees * milliseconds_per_degree)
    };

    std::this_thread::sleep_for(duration);

    Stop_car();
}
void MotorController::move_motor_backward(const MotorID motorid,const MotorSpeed speed)
{
    std::vector<uint8_t>motor_comand;
    motor_comand.push_back(static_cast<std::uint8_t>(motorid));
    motor_comand.push_back(0x01);
    motor_comand.push_back(static_cast<std::uint8_t>(speed));

    GLOBALI2C_Controller.writeRegister(0x01,motor_comand);
}

void MotorController::Stop_car()
{
    move_motor_forward(MotorID::FRONT_LEFT, MotorSpeed::_0PERC);
    move_motor_forward(MotorID::FRONT_RIGHT, MotorSpeed::_0PERC);
    move_motor_forward(MotorID::REAR_LEFT, MotorSpeed::_0PERC);
    move_motor_forward(MotorID::REAR_RIGHT, MotorSpeed::_0PERC);
}

void MotorController::move_motor_forward(const MotorID motorid,const MotorSpeed speed)
{
    std::vector<uint8_t>motor_comand;
    motor_comand.push_back(static_cast<std::uint8_t>(motorid));
    motor_comand.push_back(0x00);
    motor_comand.push_back(static_cast<std::uint8_t>(speed));

    GLOBALI2C_Controller.writeRegister(0x01,motor_comand);
}