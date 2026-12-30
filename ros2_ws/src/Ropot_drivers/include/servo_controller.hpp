#pragma once

#include "i2c_controller.hpp"
#include <cstdint>

enum class ServoID : std::uint8_t
{
    VerticalServo = 2,
    HorizontalServo = 1
};

class ServoController
{
public:
    ServoController();
    ~ServoController() = default;

    void Set_Angle(const ServoID servo, const std::uint8_t angle);

    void Set_VerticalServo_Angle(const std::uint8_t angle);
    void Set_HorizontalServo_Angle(const std::uint8_t angle);

private:
    static constexpr std::uint8_t SERVO_REGISTER = 0x02;

    static constexpr std::uint8_t MAX_ANGLE_VERTICAL = 90;
    static constexpr std::uint8_t MAX_ANGLE_HORIZONTAL = 180;
    
    static constexpr std::uint8_t INIT_HORIZONTAL = 90;
    static constexpr std::uint8_t INIT_VERTICAL = 20;


};
