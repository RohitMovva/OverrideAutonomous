#pragma once

#include "hardware/enhanced_digital_out.hpp"
#include "hardware/lift.hpp"
#include "pros/distance.hpp"
#include "pros/motor_group.hpp"
#include <cstdint>

/**
 * @brief Claw on the end of the lift: a piston that opens and closes it, two 5.5W roller
 *        motors that always spin together, a clamp distance sensor that sees a piece in
 *        the jaws and a tower distance sensor that sees the tower while scoring.
 *
 *  ROLLERS
 *   Spin inward at IDLE_MV all the time (driver and auton alike). The one exception is
 *   the score macro: from the moment it sees the tower until the tower is out of sight
 *   they run at REVERSE_MV.
 *
 *  AUTO-CLAMP
 *   With the lift resting on the bottom (Lift::is_home) and the claw open, a piece seen
 *   by the clamp sensor under CLAMP_MM for CLAMP_CONFIRM_TICKS ticks in a row closes the
 *   claw. The sensor must first read clear (over CLAMP_CLEAR_MM) after the claw last
 *   opened, so opening the claw on a piece that is still in the jaws (R2, or the end of a
 *   score) does not snap it straight shut again.
 *
 *  SCORE MACRO (@ref score, DOWN in driver control, lift_state 1 in a route)
 *   Only with the claw closed. Every step logs.
 *   1. DESCEND: the lift lowers at SCORE_DESCEND_MV until the tower sensor reads under
 *      TOWER_MM for TOWER_CONFIRM_TICKS ticks. @ref score_at instead runs the lift to a
 *      given angle and ignores the sensor. After SCORE_DESCEND_TIMEOUT_MS, or if the lift
 *      reaches the bottom, it releases where it is.
 *   2. RELEASE: the lift holds, the claw opens and the rollers reverse, until the tower
 *      sensor has read clear (over TOWER_MM) for TOWER_CONFIRM_TICKS ticks: the robot has
 *      driven off. In auton it also ends after SCORE_RELEASE_TIMEOUT_MS, so a sensor that
 *      never clears cannot strand the lift up.
 *   3. LOWER: rollers back to idle, the lift returns to the bottom. Done (IDLE) once it
 *      rests there, with the claw open and the auto-clamp armed for the next piece.
 *   @ref cancel (the driver touching L1, L2 or R2) stops it wherever it is.
 *
 *  Every tick the macro runs, and every LOG_PERIOD_MS otherwise, it logs a CLAWCTL line.
 *  Distances, voltages and timings are first guesses. TUNE them on the robot.
 */
class Claw
{
public:
    enum class State
    {
        IDLE,    ///< no macro: rollers idle, auto-clamp live
        DESCEND, ///< score step 1
        RELEASE, ///< score step 2
        LOWER    ///< score step 3
    };

    /// Piston output that closes the claw. PLACEHOLDER: flip if R2 opens when it should close.
    static constexpr bool CLOSED_STATE = true;

    /// Roller voltage at idle, mV (sign = inward). Direction PLACEHOLDER.
    static constexpr int IDLE_MV = 8000;
    /// Roller voltage while the score macro sees the tower, mV
    static constexpr int REVERSE_MV = -8000;

    /// Clamp sensor reading under which a piece counts as in the jaws, mm. TUNE
    static constexpr int CLAMP_MM = 60;
    /// Reading over which the jaws count as empty (arms the auto-clamp), mm. TUNE
    static constexpr int CLAMP_CLEAR_MM = 100;
    /// Consecutive in-range ticks before the claw closes
    static constexpr int CLAMP_CONFIRM_TICKS = 3;

    /// Tower sensor reading under which the tower counts as seen, mm. TUNE
    static constexpr int TOWER_MM = 180;
    /// Consecutive ticks a tower reading (seen, or clear) must hold to count
    static constexpr int TOWER_CONFIRM_TICKS = 2;

    /// Lift voltage while descending onto the tower, mV (negative = down). TUNE
    static constexpr int SCORE_DESCEND_MV = -8000;
    /// Longest the descent looks for the tower before releasing where it is
    static constexpr uint32_t SCORE_DESCEND_TIMEOUT_MS = 1500;
    /// Auton only: longest the release waits for the tower to clear before lowering
    static constexpr uint32_t SCORE_RELEASE_TIMEOUT_MS = 1000;

    /// CLAWCTL line period outside the macro
    static constexpr uint32_t LOG_PERIOD_MS = 100;

    Claw(pros::MotorGroup &rollers, EnhancedDigitalOut &piston, pros::Distance &clamp_sensor,
         pros::Distance &tower_sensor, Lift &lift);

    /// Call once in initialize(). The claw starts CLOSED (holding a preload).
    void initialize();

    void open();
    void close();
    /// R2: open if closed, close if open. Cancels a score macro first.
    void toggle();
    bool is_closed() const { return closed_; }

    /// Start the score macro (needs the claw closed)
    void score();
    /// Score macro that lowers to @p lift_deg instead of looking for the tower
    void score_at(double lift_deg);
    /// Stop the score macro where it is; the lift holds, rollers go back to idle
    void cancel();
    /// Lift to the bottom with the claw open, ready for the auto-clamp (lift_state 2)
    void ready_for_piece();

    /// Auton: the release step ends after SCORE_RELEASE_TIMEOUT_MS even if the tower
    /// sensor never clears. Driver control waits for the driver instead.
    void set_auton(bool auton) { auton_ = auton; }

    bool in_score() const { return state_ != State::IDLE; }
    /// The macro has let go of the piece (RELEASE): a wait_lift hold on a score is over
    bool score_released() const { return state_ == State::RELEASE || state_ == State::LOWER; }
    State state() const { return state_; }
    static const char *state_name(State s);

    int clamp_mm() const;
    int tower_mm() const;
    int roller_mv() const { return roller_mv_; }

    /// Call every Config::DT ms, after the lift's commands and before Lift::update()
    void update();

private:
    void set_piston(bool closed, const char *why);
    void enter(State s, const char *why);
    void update_auto_clamp(int clamp);
    void log_state(int clamp, int tower);

    pros::MotorGroup &rollers_;
    EnhancedDigitalOut &piston_;
    pros::Distance &clamp_sensor_;
    pros::Distance &tower_sensor_;
    Lift &lift_;

    State state_ = State::IDLE;
    bool closed_ = true;
    bool auton_ = false;
    bool seen_clear_ = false;  ///< clamp sensor read clear since the claw last opened
    int clamp_ticks_ = 0;      ///< consecutive in-range clamp readings
    int tower_seen_ticks_ = 0; ///< consecutive tower-seen readings
    int tower_clear_ticks_ = 0;///< consecutive tower-clear readings
    double score_at_deg_ = -1.0; ///< score_at() target; < 0 = look for the tower
    uint32_t state_start_ms_ = 0;
    int roller_mv_ = 0;
    uint32_t last_log_ms_ = 0;
};
