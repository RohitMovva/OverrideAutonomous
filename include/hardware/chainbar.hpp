#ifndef CHAINBAR_HPP
#define CHAINBAR_HPP

#include "controllers/pid_controller.hpp"
#include "hardware/enhanced_digital_out.hpp"
#include "pros/motors.hpp"
#include <array>
#include <cstdint>

/**
 * @brief Chainbar: a bar swung by one 5.5W motor, with a piston claw on the end.
 *
 *  COMPONENTS
 *   - Bar motor:  the bar's only actuator and its position reference. The motor's own
 *                 encoder is zeroed at the boot pose in @ref initialize(); every angle
 *                 in this class is in BAR degrees from there (motor deg / GEAR_RATIO,
 *                 positive = BAR_DIRECTION). Driven by voltage from a PID on that angle,
 *                 with derivative on the motor's measured velocity and a gravity
 *                 feedforward of KG_MV * cos(angle - HORIZONTAL_DEG).
 *   - Claw piston: one solenoid, open or closed (CLAW_OPEN_STATE says which level is
 *                 open). A close counts as done CLAW_CLOSE_MS after it is commanded.
 *
 *  POSES (target angle + claw)
 *   - Pickup:  STACK, PIN                                       claw OPEN
 *   - Prime:   ALLIANCE_EMPTY, ALLIANCE_PIN, NEUTRAL_PIN        claw CLOSED
 *   - DORMANT: the pose driver control holds                    claw OPEN
 *   - BOOT:    where the bar was at initialize() (angle 0, the  claw CLOSED
 *              DORMANT angle: the robot starts with the bar there)
 *   Any pose can be commanded from any other. A pickup or DORMANT opens the claw and
 *   moves at once.
 *
 *  PRIME SEQUENCE (any prime pose commanded while the claw is open)
 *   1. CLAMPING: the claw closes and the bar holds where it is for CLAW_CLOSE_MS, so
 *      the bar never swings away before the piece is gripped.
 *   2. MOVING:   the bar runs to the prime angle with the claw closed.
 *   With the claw already closed, step 1 is skipped.
 *
 *  SETTLING
 *   MOVING ends in HOLDING once the bar is inside ANGLE_TOLERANCE_DEG and slower than
 *   SETTLE_DPS. HOLDING keeps the PID running on the target so the bar holds against
 *   gravity. A move that has not settled after MOVE_TIMEOUT_MS is logged and holds
 *   where it got to instead, so a jammed bar cannot cook the motor pushing on it.
 *
 *  LOGGING
 *   One CHAINDBG line per tick while CLAMPING or MOVING, plus the tick it settles
 *   (tests/log_analysis/chainbar_parser.py). Nothing while HOLDING.
 *
 *  TUNING
 *   Pose angles start at the *_DEG constants but are runtime values: @ref set_pose_angle
 *   changes one until reboot and logs a `CHAINTUNE <POSE>_DEG=<deg>` line to copy back
 *   into this header. @ref toggle_claw flips the claw by hand until the next pose
 *   command. Both are for the driver-control tuning buttons (CHAINBAR_TUNING in
 *   main.cpp).
 *
 * Driver control starts in @ref dormant() and RIGHT cycles DORMANT -> PIN -> NEUTRAL_PIN
 * -> ALLIANCE_EMPTY, which opens the claw once settled and returns to DORMANT 200 ms
 * later (opcontrol in main.cpp).
 * Autonomous commands poses from the route's `chainbar` action slot
 * (Robot::processAction). Call @ref update() every Config::DT ms; nothing moves
 * outside it.
 */
class Chainbar
{
public:
    enum class Pose
    {
        BOOT,           ///< the angle the bar was zeroed at, claw closed
        STACK,          ///< pickup: claw open over a stack
        PIN,            ///< pickup: claw open over a pin
        ALLIANCE_EMPTY, ///< prime: claw closed
        ALLIANCE_PIN,   ///< prime: claw closed
        NEUTRAL_PIN,    ///< prime: claw closed
        DORMANT         ///< driver rest pose, claw open
    };

    enum class State
    {
        CLAMPING, ///< prime commanded: claw closing, bar holding where it is
        MOVING,   ///< running to the pose's angle
        HOLDING   ///< on target (or timed out), PID holding the angle
    };

    /// Sign applied to every bar voltage (and the encoder) so that positive in this
    /// class = the bar's positive direction.
    static constexpr int BAR_DIRECTION = 1;
    /// Motor degrees per bar degree (motor turns / bar turns)
    static constexpr double GEAR_RATIO = 4.0;
    /// Solenoid level that opens the claw
    static constexpr bool CLAW_OPEN_STATE = false;
    /// How long the claw takes to close; the prime sequence holds the bar this long.
    static constexpr uint32_t CLAW_CLOSE_MS = 250;

    /// Pose angles, bar deg from the boot pose. The bar starts in DORMANT, so DORMANT is 0.
    /// 2026-10-18: re-zeroed from the old all-the-way-down start; every angle (limits and
    /// HORIZONTAL_DEG too) moved by -65, the old DORMANT_DEG.
    static constexpr double STACK_DEG = -62.0;
    static constexpr double PIN_DEG = -9.0;
    static constexpr double ALLIANCE_EMPTY_DEG = -30.0;
    static constexpr double ALLIANCE_PIN_DEG = -15.0;
    static constexpr double NEUTRAL_PIN_DEG = 0.0;
    static constexpr double DORMANT_DEG = 0.0;
    /// Soft limits on any target, bar deg.
    static constexpr double MIN_ANGLE_DEG = -75.0;
    static constexpr double MAX_ANGLE_DEG = 0.0;

    /// PID gains, mV per bar deg (kP), per deg*s (kI), per deg/s (kD).
    static constexpr double KP = 1400.0;
    static constexpr double KI = 20.0;
    static constexpr double KD = 5.0;
    /// Integral only accumulates inside this many deg of the target
    static constexpr double KI_BAND_DEG = 10.0;
    /// Integral clamp, deg*s
    static constexpr double INTEGRAL_LIMIT = 110.0;
    /// Gravity feedforward at horizontal, mV. 0 until measured.
    static constexpr double KG_MV = 20.0;
    /// Bar angle (deg from boot) at which the bar is horizontal, for the gravity term. TUNE
    static constexpr double HORIZONTAL_DEG = -35.0;
    /// Voltage cap, mV (positive)
    static constexpr int MAX_MV = 12000;

    /// A move settles inside this much of its target... TUNE
    static constexpr double ANGLE_TOLERANCE_DEG = 3.0;
    /// ...while turning slower than this, bar deg/s. TUNE
    static constexpr double SETTLE_DPS = 20.0;
    /// Longest a move runs before it gives up and holds where it got to
    static constexpr uint32_t MOVE_TIMEOUT_MS = 5000;

    Chainbar(pros::Motor &motor, EnhancedDigitalOut &claw);

    /// Zero the encoder at the boot pose, set brake mode and close the claw. Call once.
    void initialize();

    void pickup_stack() { command(Pose::STACK); }
    void pickup_pin() { command(Pose::PIN); }
    void prime_alliance_empty() { command(Pose::ALLIANCE_EMPTY); }
    void prime_alliance_pin() { command(Pose::ALLIANCE_PIN); }
    void prime_neutral_pin() { command(Pose::NEUTRAL_PIN); }
    /// Claw open, bar to DORMANT_DEG. The pose driver control holds
    void dormant() { command(Pose::DORMANT); }
    /// Go to @p pose (see class docs). Re-commanding the current pose is a no-op.
    void command(Pose pose);

    /// Tuning: angle @p pose runs to from now on (clamped to the soft limits), until
    /// reboot. Retargets at once if the bar is in that pose. Ignored for BOOT.
    void set_pose_angle(Pose pose, double deg);
    /// Tuning: flip the claw by hand. The next pose command puts it back where the pose
    /// wants it.
    void toggle_claw();

    void update();

    Pose pose() const { return pose_; }
    State state() const { return state_; }
    bool is_settled() const { return state_ == State::HOLDING; }
    bool claw_open() const { return claw_open_; }
    /// Bar angle, deg from the boot pose (positive = BAR_DIRECTION)
    double get_angle() const;
    /// Bar speed, deg/s
    double get_velocity_dps() const;
    /// Angle the PID is holding or running to
    double target_angle() const { return target_deg_; }
    /// Angle @p pose currently runs to (the header default unless tuned)
    double angle_for(Pose pose) const { return angles_[static_cast<std::size_t>(pose)]; }
    /// Last voltage sent to the motor (mV, before BAR_DIRECTION)
    int last_mv() const { return last_mv_; }

    /// The header's *_DEG default for @p pose
    static double pose_angle(Pose pose);
    static bool pose_claw_open(Pose pose);
    static const char *pose_name(Pose pose);
    static const char *state_name(State state);

private:
    void set_claw(bool open);
    void start_move();
    /// PID + gravity toward target_deg_, sent to the motor
    void drive_to_target();
    /// One CHAINDBG line, see "LOGGING"
    void log_debug_state() const;

    pros::Motor &motor_;
    EnhancedDigitalOut &claw_;
    PIDController pid_;

    Pose pose_ = Pose::BOOT;
    State state_ = State::HOLDING;
    bool claw_open_ = false;
    double target_deg_ = 0.0;
    /// Per-pose target angles, indexed by Pose; see "TUNING"
    std::array<double, static_cast<std::size_t>(Pose::DORMANT) + 1> angles_{};
    uint32_t clamp_start_ms_ = 0; ///< pros::millis() when CLAMPING began
    uint32_t move_start_ms_ = 0;  ///< pros::millis() when MOVING began
    int last_mv_ = 0;
};

#endif // CHAINBAR_HPP
