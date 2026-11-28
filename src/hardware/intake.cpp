#include "hardware/intake.hpp"
#include "utilities/logger.hpp"

Intake::Intake(pros::MotorGroup &motors)
    : motors_(motors)
{
}

void Intake::set_state(int state)
{
    if (state == state_)
        return;
    state_ = state;
    Logger::getInstance()->log("Intake state -> %d", state_);
}

void Intake::update()
{
    switch (state_)
    {
    case 1:
        motors_.move_voltage(MAX_VOLTAGE);
        break;
    case 2:
        motors_.move_voltage(-MAX_VOLTAGE);
        break;
    default:
        motors_.move_voltage(0);
        break;
    }
}
