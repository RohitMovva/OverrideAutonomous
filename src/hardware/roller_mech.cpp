#include "hardware/roller_mech.hpp"
#include "utilities/logger.hpp"
#include <cmath>

RollerMech::RollerMech(pros::Motor &motor)
    : motor_(motor)
{
}

void RollerMech::initialize()
{
    motor_.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    motor_.tare_position();
    motor_.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    target_deg_ = 0.0;
}

void RollerMech::half_turn()
{
    target_deg_ += TURN_DEG;
    motor_.move_absolute(target_deg_, TURN_RPM);
    Logger::getInstance()->log("Roller half turn -> %.0f deg (at %.0f)", target_deg_, motor_.get_position());
}

bool RollerMech::is_turning() const
{
    // Within 5 deg of the target counts as there
    return std::fabs(motor_.get_position() - target_deg_) > 5.0;
}
