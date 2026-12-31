#include "./../include/ultrasonic_controller.hpp"
#include <iostream>


UltrasonicController::UltrasonicController()
{
    GLOBALI2C_Controller.writeRegister(ultrasonic_switch_register,1);
}

UltrasonicController::~UltrasonicController()
{
    try
    {
        /* code */
        GLOBALI2C_Controller.writeRegister(ultrasonic_switch_register,0);
    }
    catch(const std::exception& e)
    {
        std::cerr << e.what() << '\n';
    }
    
}

std::uint16_t UltrasonicController::Read_Distance_cm()
{
    const std::uint16_t High_byte = GLOBALI2C_Controller.readRegisterByte(ultrasonic_Read_High_reg);
    const std::uint16_t Low_byte = GLOBALI2C_Controller.readRegisterByte(ultrasonic_Read_low_reg);
    std::uint16_t Distance_mm = (High_byte <<8) | Low_byte ;
    return Distance_mm /10;
}