#pragma once
#include "./../include/i2c_controller.hpp"
#include <chrono>
#include <thread>
#include <cmath>



enum class MotorID 
{
    FRONT_LEFT=0,
    FRONT_RIGHT,
    REAR_LEFT,
    REAR_RIGHT,

};
enum class RotationDirection
{
    CLOCKWISE,
    COUNTERCLOCKWISE
};
enum class MotorSpeed
{
    _0PERC=0,
    _25PERC=64,
    _50PERC=128,
    _75PERC=192,
    _100PERC=255
};
enum class CAR_ANGLE 
{
    ANGLE_0,
    ANGLE45,
    ANGLE60,
    ANGLE90,
    ANGLE120,
    ANGLE135,
    ANGLE180,
    ANGLE225,
    ANGLE240,
    ANGLE270,
    ANGLE360
};
class MotorController
{

public:
    MotorController()=default;
    ~MotorController()=default;


    void Stop_car();
    void Move_car_forward(const MotorSpeed speed);
    void Move_car_backward(const MotorSpeed speed);
    void Move_car_left(const MotorSpeed speed);
    void Move_car_right(const MotorSpeed speed);
    void rotate_Car(const CAR_ANGLE angle, const RotationDirection direction, const MotorSpeed speed, const double milliseconds_per_degree);

    private:
    void move_motor_backward(const MotorID motorid,const MotorSpeed speed);
    void move_motor_forward(const MotorID motorid,const MotorSpeed speed);
};