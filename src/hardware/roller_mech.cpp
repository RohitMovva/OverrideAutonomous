#include "hardware/roller_mech.hpp"
#include "utilities/logger.hpp"

RollerMech::RollerMech(Differential &differential)
    : diff_(differential)
{
}

bool RollerMech::half_turn()
{
    if (!diff_.intake_turn(MOTOR_DEG_PER_HALF_TURN, TURN_RPM))
    {
        Logger::getInstance()->log("Roller half turn refused: the lift has the differential");
        return false;
    }
    Logger::getInstance()->log("Roller half turn (%.0f motor deg)", MOTOR_DEG_PER_HALF_TURN);
    return true;
}
