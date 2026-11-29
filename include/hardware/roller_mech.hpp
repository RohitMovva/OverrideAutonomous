#pragma once

#include "hardware/differential.hpp"

/**
 * @brief Field roller spinner, geared to the intake side of the differential.
 *
 * Driver-triggered (no optical sensor for now): each @ref half_turn turns the roller a
 * further 180 deg by turning the intake side MOTOR_DEG_PER_HALF_TURN (the intake turns
 * with it). Presses stack while a turn is running. Like the intake it never takes the
 * motors from the lift: a press while the lift owns them is refused and logged.
 *
 * The automatic version (optical sensor, seek / overrun / lockout) is in git history
 * (tag planes-bot-final, src/hardware/roller_mech.cpp) for when a port comes back.
 */
class RollerMech
{
public:
    /// Intake-side motor degrees (each motor) for 180 deg of roller. PLACEHOLDER: set from
    /// the roller's gearing to the differential
    static constexpr double MOTOR_DEG_PER_HALF_TURN = 180.0;
    /// Motor speed for a turn, cartridge rpm. TUNE
    static constexpr int TURN_RPM = 100;

    explicit RollerMech(Differential &differential);

    /// Turn the roller a further 180 deg; false (and nothing happens) while the lift owns
    /// the motors
    bool half_turn();

    bool is_turning() const { return diff_.turning(); }

private:
    Differential &diff_;
};
