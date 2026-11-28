#pragma once

#include "pros/motors.hpp"

/**
 * @brief Field roller spinner on its own 5.5W motor, driver-triggered.
 *
 * TEMPORARY: the optical sensor is out (no smart port left), so there is no automatic
 * colour seeking. Each @ref half_turn turns the motor a further TURN_DEG under the motor's
 * own position control. Presses stack: a press while still turning adds another TURN_DEG
 * to the target instead of restarting from where the motor is.
 *
 * The automatic version (optical sensor, seek / overrun / lockout) is in git history
 * (tag planes-bot-final, src/hardware/roller_mech.cpp) for when the port comes back.
 */
class RollerMech
{
public:
    /// Motor degrees per press
    static constexpr double TURN_DEG = 180.0;
    /// Motor speed for a turn, rpm (the 5.5W motor tops out at 200). TUNE
    static constexpr int TURN_RPM = 200;

    explicit RollerMech(pros::Motor &motor);

    /// Call once in initialize(): degrees as encoder units, zeroed, holds between turns
    void initialize();

    /// Turn a further TURN_DEG
    void half_turn();

    /// True until the motor reaches the last target
    bool is_turning() const;

private:
    pros::Motor &motor_;
    double target_deg_ = 0.0;
};
