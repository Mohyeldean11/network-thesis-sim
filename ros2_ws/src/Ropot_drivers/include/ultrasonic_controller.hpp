#pragma once

#include "i2c_controller.hpp"



class UltrasonicController
{
public:
    UltrasonicController();
    ~UltrasonicController();
    std::uint16_t Read_Distance_cm();
private:
    static constexpr std::uint8_t ultrasonic_switch_register{0x07};
    static constexpr std::uint8_t ultrasonic_Read_low_reg{0x1A};
    static constexpr std::uint8_t ultrasonic_Read_High_reg{0x1B};
};