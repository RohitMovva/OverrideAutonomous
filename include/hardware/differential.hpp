#pragma once

#include "pros/motors.hpp"
#include <cstdint>

/**
 * @brief Two 11W motors on a differential that is shared by the lift and the intake.
 *
 *  Both motors turning the same way drive the lift ("lift side": M1 = M2); turning
 *  opposite ways drives the intake and the roller geared to it ("intake side":
 *  M1 = -M2). Only one side is driven at a time (OWNERSHIP). Raising the lift with
 *  the intake running would mean mixing the two, and nothing needs it.
 *
 *  OWNERSHIP
 *   The lift has priority, as it had over the old PTO. Lift::update claims the motors
 *   (lift_voltage / lift_velocity) on every tick it is not resting on the bottom, and
 *   releases them (release_lift) when it rests there. The intake side may only drive
 *   while the lift has released them: intake_voltage and intake_turn do nothing while
 *   lift_owned(). An intake command must not run with the lift raised: opposite spins
 *   put no torque on the lift side, so nothing would hold the lift up.
 *
 *  DIRECTIONS (PLACEHOLDER), checked in this order on the robot:
 *   1. Hold L1. If the intake spins instead of the lift moving, the two motors' port
 *      signs disagree: negate ONE of them in main.cpp.
 *   2. If the lift then goes down, negate BOTH ports.
 *   3. If R1 then outtakes, flip INTAKE_DIRECTION below (the ports are right by then).
 *
 *  TELEMETRY
 *   The lift side reads as the mean of the two motors (voltage, speed, position) and
 *   the sum of their torque and current; LIFTCTL logs those, so its fields mean the same
 *   as with one lift motor. DIFFCTL logs both motors raw (see log_state).
 */
class Differential
{
public:
    enum class Owner
    {
        NONE,   ///< nobody drove the motors this tick: they coast
        LIFT,
        INTAKE, ///< intake voltage
        TURN    ///< intake-side position move (a roller half turn)
    };

    /// +1 or -1: which intake-side spin intakes (M1 = +V, M2 = -V for +1). PLACEHOLDER
    static constexpr int INTAKE_DIRECTION = 1;
    /// A TURN is done once both motors are within this of their targets, motor degrees
    static constexpr double TURN_TOLERANCE_DEG = 5.0;
    /// DIFFCTL line period while nothing is moving
    static constexpr uint32_t LOG_PERIOD_MS = 100;

    Differential(pros::Motor &m1, pros::Motor &m2);

    /// Call once in initialize(): degrees as encoder units, zeroed, coasting at zero
    void initialize();

    // ---- lift side (same direction) ----
    /// Drive the lift side at @p millivolts (positive = up); claims the motors
    void lift_voltage(int millivolts);
    /// Run the lift side under the motors' velocity control at @p rpm (cartridge); claims
    void lift_velocity(int rpm);
    /// The lift is resting: give the motors up (they coast until the intake side drives)
    void release_lift();
    bool lift_owned() const { return owner_ == Owner::LIFT; }

    // ---- intake side (opposite directions) ----
    /// Drive the intake side at @p millivolts (positive = intake). Ignored while the lift
    /// owns the motors or a turn is running; 0 stops the intake.
    void intake_voltage(int millivolts);
    /// Turn the intake side a further @p motor_deg (each motor, opposite ways) at @p rpm
    /// under the motors' position control. Refused (false) while the lift owns them.
    bool intake_turn(double motor_deg, int rpm);
    bool turning() const { return owner_ == Owner::TURN; }

    Owner owner() const { return owner_; }
    static const char *owner_name(Owner o);

    // ---- lift-side telemetry (the pair as one lift motor) ----
    double lift_position_deg() const;   ///< mean motor position, deg
    double lift_rpm() const;            ///< mean motor speed, cartridge rpm
    int lift_measured_mv() const;       ///< mean applied voltage
    double lift_torque_nm() const;      ///< sum of the motors' torque estimates
    int current_ma() const;             ///< sum of the motors' current
    double temperature_c() const;       ///< hotter motor

    /// Call once per tick after every command: finishes a TURN and logs DIFFCTL
    void update();

private:
    void log_state();

    pros::Motor &m1_;
    pros::Motor &m2_;
    Owner owner_ = Owner::NONE;
    double turn_m1_target_ = 0.0;   ///< motor positions the TURN runs to, deg
    double turn_m2_target_ = 0.0;
    int last_m1_mv_ = 0;            ///< commanded, for the log
    int last_m2_mv_ = 0;
    uint32_t last_log_ms_ = 0;
};
