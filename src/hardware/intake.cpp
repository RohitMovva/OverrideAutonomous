#include "hardware/intake.hpp"
#include "utilities/logger.hpp"

Intake::Intake(Differential &differential)
    : diff_(differential)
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
    // Differential::intake_voltage does nothing while the lift owns the motors or a
    // roller turn is running, so the commanded state simply waits for them
    switch (state_)
    {
    case 1:
        diff_.intake_voltage(MAX_VOLTAGE);
        break;
    case 2:
        diff_.intake_voltage(-MAX_VOLTAGE);
        break;
    default:
        diff_.intake_voltage(0);
        break;
    }
}
