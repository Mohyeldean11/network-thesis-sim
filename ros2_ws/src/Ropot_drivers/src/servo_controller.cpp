
#include "./../include/servo_controller.hpp"
#include <stdexcept>
#include <vector>

ServoController::ServoController()
{
    // Initial servo positioning will be configured here.
    Set_VerticalServo_Angle(INIT_VERTICAL);
    Set_HorizontalServo_Angle(INIT_HORIZONTAL);
}

void ServoController::Set_Angle(const ServoID servo, const std::uint8_t angle)
{
    if
    (
       (servo == ServoID::VerticalServo && angle > MAX_ANGLE_VERTICAL) ||
       (servo == ServoID::HorizontalServo && angle > MAX_ANGLE_HORIZONTAL)
    ) 
    {
        throw std::invalid_argument("Servo angle must be between 0 and 180 degrees");
    }


    std::vector<std::uint8_t> servo_command;

    servo_command.push_back(static_cast<std::uint8_t>(servo));
    servo_command.push_back(angle);

    GLOBALI2C_Controller.writeRegister(SERVO_REGISTER,servo_command);
}

void ServoController::Set_VerticalServo_Angle(const std::uint8_t angle)
{
    Set_Angle(ServoID::VerticalServo, angle);
}

void ServoController::Set_HorizontalServo_Angle(const std::uint8_t angle)
{
    Set_Angle(ServoID::HorizontalServo, angle);
}
