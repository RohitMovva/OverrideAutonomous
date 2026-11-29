#ifndef LIFT_HPP
#define LIFT_HPP

#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include <cstdint>

/**
 * @brief Six-bar lift with a four-bar on top, driven through a linkage at the bottom of
 *        the robot by one 11W motor (red cartridge, 12T -> 48T).
 *
 *  COMPONENTS
 *   - Motor: drives the bottom linkage. Owns nothing else and shares with nothing.
 *   - Rotation sensor: on the joint between the six-bar and the four-bar. Zeroed in
 *     @ref initialize with the lift fully down, so every angle in this class is the
 *     sensor's degrees above the bottom. Raising the lift must raise the reading; if it
 *     falls, reverse the sensor with a negative port in main.cpp.
 *
 *  CONTROL
 *   The bands carry the lift's weight, so there is no gravity term. Every command goes
 *   through one voltage slew limiter (ACCEL_MV_PER_TICK when the voltage grows,
 *   DECEL_MV_PER_TICK when it shrinks or reverses), so nothing here can step the
 *   voltage and jerk the robot: the lift is heavy enough to rock the chassis.
 *
 *   - Driver: hold @ref move_up or @ref move_down every tick. The lift runs at
 *     MANUAL_MV, eased off over SOFT_LIMIT_ZONE_DEG before either end so it never hits
 *     a stop at speed. On release the voltage slews to zero (STOPPING) and, once the
 *     lift has slowed under HOLD_CAPTURE_DEG_S (or after STOP_TIMEOUT_MS), it holds
 *     where it came to rest (HOLD).
 *   - Auton: @ref move_to runs to an angle under PID (MOVE), then holds there once it
 *     has been within TOLERANCE_DEG for SETTLE_MS. @ref return_home is move_to(0),
 *     which ends resting on the bottom (HOME) with HOME_REST_MV instead of holding.
 *   - HOLD is a PD loop (plus a small integral) on the rotation sensor, limited to
 *     HOLD_MAX_MV.
 *
 *  SWEEP (@ref sweep, the driver's UP): banding data. The lift runs at a constant, slow
 *  SWEEP_RPM under the motor's own velocity control from the bottom to SWEEP_MARGIN_DEG
 *  under the top and back, SWEEP_CYCLES times, pausing SWEEP_PAUSE_MS at each end, then
 *  holds. Every angle is crossed once rising and once falling at the same speed, so
 *  tools/lift_banding/from_logs.py averages the two to cancel friction and is left with
 *  gravity + band torque. L1 / L2 (or any other command) ends it.
 *
 *  Every tick the lift moves, and every LOG_PERIOD_MS while it holds or rests, it logs
 *  one LIFTCTL line (see log_state()). The old robot's LIFTDBG lines are a different
 *  stream; tests/log_analysis still reads those from the old logs.
 *
 *  All gains, limits and speeds below are first guesses for a robot that has not run
 *  yet. TUNE them on the robot.
 */
class Lift
{
public:
    enum class State
    {
        HOME,     ///< resting on the bottom stop at HOME_REST_MV
        HOLD,     ///< holding hold_target_deg_ under PID
        MANUAL,   ///< driver is holding L1 or L2
        STOPPING, ///< driver let go: slewing to zero, waiting for the lift to slow down
        MOVE,     ///< running to move_target_deg_ under PID (auton)
        SWEEP     ///< banding sweep: constant slow speed up and down the travel
    };

    /// Motor voltage while the driver holds a button, mV
    static constexpr int MANUAL_MV = 12000;
    /// Largest voltage increase per 10 ms tick, mV (0 -> 12 V in 300 ms). TUNE
    static constexpr int ACCEL_MV_PER_TICK = 400;
    /// Largest voltage decrease per 10 ms tick, mV (12 V -> 0 in 300 ms). TUNE
    static constexpr int DECEL_MV_PER_TICK = 400;

    /// Highest sensor angle the lift is driven to, degrees above the bottom.
    /// PLACEHOLDER: read the real top from the brain screen and set this a little under it.
    static constexpr double MAX_ANGLE_DEG = 100.0;
    /// Lowest angle driven to; the bottom stop is 0
    static constexpr double MIN_ANGLE_DEG = 0.0;
    /// Manual voltage tapers to zero over this many degrees before either limit
    static constexpr double SOFT_LIMIT_ZONE_DEG = 10.0;
    /// Smallest manual voltage inside the taper, so the lift still reaches the limit, mV
    static constexpr int SOFT_LIMIT_MIN_MV = 2500;

    /// After a release, hold once the lift is slower than this (deg/s)
    static constexpr double HOLD_CAPTURE_DEG_S = 10.0;
    /// ... or this long after the release, whichever comes first
    static constexpr uint32_t STOP_TIMEOUT_MS = 400;

    /// Hold / move PID, in mV per degree, mV per (deg/s) and mV per (degree * s). TUNE
    static constexpr double KP = 300.0;
    static constexpr double KD = 15.0;
    static constexpr double KI = 0.0;
    /// Integral contribution is clamped to this, mV
    static constexpr int INTEGRAL_LIMIT_MV = 2000;
    /// Largest PID output while holding, mV
    static constexpr int HOLD_MAX_MV = 6000;
    /// Largest PID output while running to an angle, mV
    static constexpr int MOVE_MAX_MV = 12000;

    /// A move is done once within this of its target ...
    static constexpr double TOLERANCE_DEG = 2.0;
    /// ... for this long
    static constexpr uint32_t SETTLE_MS = 100;
    /// A move that has not settled after this long holds where it is
    static constexpr uint32_t MOVE_TIMEOUT_MS = 2500;

    /// At or below this angle, a move to the bottom rests instead of holding
    static constexpr double HOME_TOLERANCE_DEG = 2.0;
    /// Voltage while resting on the bottom; negative presses down. 0 lets the motor rest.
    static constexpr int HOME_REST_MV = 0;

    /// LIFTCTL line period while the lift holds or rests
    static constexpr uint32_t LOG_PERIOD_MS = 100;

    /// Sweep speed, cartridge rpm (the crank turns at a quarter of it: 16 rpm = 24 deg/s
    /// of lift). Slow enough that inertia is a small share of the torque. TUNE
    static constexpr int SWEEP_RPM = 16;
    /// The sweep turns back this far short of either end of the travel
    static constexpr double SWEEP_MARGIN_DEG = 4.0;
    /// Rest at each end of the sweep, ms
    static constexpr uint32_t SWEEP_PAUSE_MS = 500;
    /// Up-and-down passes per sweep
    static constexpr int SWEEP_CYCLES = 2;
    /// A sweep that has not finished after this long holds where it is
    static constexpr uint32_t SWEEP_TIMEOUT_MS = 30000;

    Lift(pros::Motor &motor, pros::Rotation &rotation);

    /// Call once in initialize(), with the lift fully down: zeroes the rotation sensor
    void initialize();

    /// Driver: call every tick L1 is held
    void move_up();
    /// Driver: call every tick L2 is held
    void move_down();
    /// Call every tick to drive at @p millivolts (positive = up) like a held button:
    /// slewed, tapered at the limits, and held where it stops once the calls end.
    /// The claw's score macro lowers the lift with it.
    void drive(int millivolts);
    /// Run to @p angle_deg (clamped to the limits) and hold there
    void move_to(double angle_deg);
    /// Run to the bottom and rest there
    void return_home();
    /// Hold where the lift is now, slewing out of whatever it was doing
    void stop();
    /// Start a banding sweep (see SWEEP above)
    void sweep();

    /// Call every Config::DT ms
    void update();

    State state() const { return state_; }
    static const char *state_name(State s);

    /// Holding or resting: nothing in flight
    bool is_settled() const { return state_ == State::HOME || state_ == State::HOLD; }
    bool is_busy() const { return !is_settled(); }
    /// Resting on the bottom
    bool is_home() const { return state_ == State::HOME; }

    /// Rotation sensor angle, degrees above the bottom
    double get_position() const;
    /// Lift speed, deg/s (positive = rising), from the change in the sensor's angle.
    /// Not Rotation::get_velocity: boot 0252 showed it ~100x under the real speed with
    /// the /100 its documented centidegrees-per-second needs.
    double get_velocity() const { return vel_est_; }
    /// Angle the lift is holding at or running to
    double target() const;
    /// Last voltage sent to the motor (after the slew limiter), mV
    int last_mv() const { return applied_mv_; }

private:
    /// Slew limit @p desired_mv against the last applied voltage, send it, remember it
    void apply(int desired_mv);
    /// PID toward @p target_deg, clamped to +-@p max_mv
    int pid(double target_deg, double pos, double vel, int max_mv);
    /// Start holding @p angle_deg
    void enter_hold(double angle_deg, const char *why);
    /// @p requested_mv tapered near the limit it drives toward (0 = at the limit)
    int manual_mv(int requested_mv, double pos) const;
    void log_state(double pos, double vel, int desired_mv);

    pros::Motor &motor_;
    pros::Rotation &rotation_;

    State state_ = State::HOME;
    int manual_mv_ = 0;       ///< set by move_up() / move_down() / drive(), consumed by update()
    int last_manual_dir_ = 0; ///< direction of the last MANUAL tick, for the log
    double hold_target_deg_ = 0.0;
    double move_target_deg_ = 0.0;
    uint32_t state_start_ms_ = 0;
    uint32_t in_tolerance_since_ms_ = 0; ///< 0 = not in tolerance
    double integral_mv_ = 0.0;
    int applied_mv_ = 0;
    /// Last tick commanded the motor directly (sweep velocity control), not through
    /// apply(): the slew limiter must start from the motor's real voltage next time
    bool direct_last_tick_ = false;
    int sweep_dir_ = 1;            ///< +1 rising, -1 falling
    int sweep_cycle_ = 0;          ///< completed up-and-down passes
    uint32_t sweep_pause_until_ = 0;
    uint32_t last_log_ms_ = 0;
    /// Filtered speed estimate (deg/s) and the angle / time it was last updated from
    double vel_est_ = 0.0;
    double vel_prev_pos_ = 0.0;
    uint32_t vel_prev_ms_ = 0;
    /// Weight of the newest sample in the speed filter (a 10 ms tick gives ~30 ms lag)
    static constexpr double VEL_FILTER_ALPHA = 0.3;
};

#endif // LIFT_HPP
