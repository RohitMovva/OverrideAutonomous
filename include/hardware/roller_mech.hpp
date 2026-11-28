#ifndef ROLLER_MECH_HPP
#define ROLLER_MECH_HPP

#include "hardware/pto.hpp"
#include "pros/optical.hpp"
#include <cstdint>

/**
 * @brief Field roller spinner. Runs off the PTO motors (INTAKE mode), no driver input.
 *
 * Fully automatic off two optical sensors (A and B), each watching for a roller. When
 * either sees a roller up close (proximity above PROXIMITY_THRESHOLD) showing a colour
 * that is NOT the target, the PTO motors spin until the target colour appears
 * (SEEKING), then keep spinning a fixed @ref OVERRUN_MS longer (OVERRUN) so the roller
 * settles fully onto the colour instead of stopping on the boundary between two.
 *
 * The sensor that starts a cycle owns it: only that sensor's colour ends SEEKING, and
 * only it leaving view stops the cycle early. The other sensor may be looking at a
 * different roller or at nothing. Once the mech is IDLE again, either can start the
 * next cycle.
 *
 * Safety aborts, all on the owning sensor:
 *  - No colour change for @ref SEEK_STALL_MS while SEEKING: the roller is not turning,
 *    so it is probably not a roller (tower, wall, game piece) or it is jammed.
 *  - @ref MAX_COLOR_CHANGES changes in one cycle without reaching the target, or
 *    @ref FIGHT_CYCLES cycles started within @ref FIGHT_WINDOW_MS: another robot is
 *    turning the roller back against us.
 * After an abort that sensor is locked out until its roller leaves view, so it cannot
 * retrigger on the same object or keep fighting, or for at most @ref LOCKOUT_MAX_MS,
 * so a sensor that never reads "out of view" cannot stay dead for the whole match. The
 * other sensor stays live.
 *
 * If the roller leaves view mid-spin the motors stop, as does losing the PTO
 * (inhibited, or shifted to LIFT).
 *
 * Shares the PTO with the lift and intake. By default it NEVER shifts it: if the PTO
 * is in LIFT mode the mech stays dormant until the intake has put it in INTAKE mode.
 * With @ref set_shifts_pto (autonomous, where no driver is running the intake) it
 * instead requests INTAKE itself, but only once a sensor actually sees a roller showing
 * the wrong colour, so the lift keeps the PTO (and its winch hold) the rest of the time.
 * Whoever owns arbitration also sets @ref set_inhibited every tick so the roller
 * only drives the motors when nobody else is using them.
 *
 * @ref set_enabled gates the whole mech: autonomous starts it disabled and a route's
 * `roller` action point turns it on and off (Robot::processAction).
 *
 * Every tick the PTO motors are running in INTAKE mode -- a roller cycle or the intake,
 * which turns the roller too since the two are geared together -- @ref update logs a
 * ROLLERDBG line with the PTO motors' measured speed, voltage and current, so the two
 * cases can be compared (tests/log_analysis). Separately, every @ref OPT_LOG_PERIOD_MS
 * it logs a ROLLEROPT line with both opticals' raw proximity and hue, the colour that
 * maps to, and the lockout flag, in every state, so PROXIMITY_THRESHOLD and the hue bands
 * can be tuned from a log.
 */
class RollerMech
{
public:
    enum class Color
    {
        UNKNOWN,
        RED,
        BLUE,
        YELLOW
    };

    /// What the mech is doing right now
    enum class State
    {
        IDLE,    ///< not driving the motors
        SEEKING, ///< spinning, waiting for the target colour
        OVERRUN  ///< target seen, spinning out the fixed OVERRUN_MS
    };

    /// Number of optical sensors (A, B)
    static constexpr int NUM_SENSORS = 2;

    /// Voltage while seeking the target colour. (sign = direction)
    static constexpr int SPIN_MV = 7200;
    /// Voltage during the overrun. Drop it below SPIN_MV to limit how far the roller
    /// coasts past the stop. Sign is taken from SPIN_MV, not from this.
    static constexpr int OVERRUN_MV = 7200;
    /// How long the roller keeps turning after the target colour appears (ms). TUNE
    static constexpr uint32_t OVERRUN_MS = 0;
    /// Optical proximity (0-255, higher = closer) above which the roller is "in view". TUNE
    static constexpr int PROXIMITY_THRESHOLD = 50;
    /// SEEKING with no colour change for this long aborts the cycle (not a roller,
    /// or jammed). TUNE
    static constexpr uint32_t SEEK_STALL_MS = 1000;
    /// This many colour changes in one cycle without reaching the target aborts it
    /// (another robot turning the roller back). TUNE
    static constexpr int MAX_COLOR_CHANGES = 4;
    /// This many cycles started by one sensor within FIGHT_WINDOW_MS locks it out
    /// (the roller keeps getting turned back after we finish). TUNE
    static constexpr int FIGHT_CYCLES = 3;
    static constexpr uint32_t FIGHT_WINDOW_MS = 3000;
    /// A lockout clears after this long even if the roller never reads out of view. TUNE
    static constexpr uint32_t LOCKOUT_MAX_MS = 2000;
    /// Period of the ROLLEROPT optical log line (ms)
    static constexpr uint32_t OPT_LOG_PERIOD_MS = 100;
    /// Hue bands (deg). TUNE against the real roller under the sensor LED
    static constexpr double RED_HUE_MAX = 20.0;    ///< red wraps: hue < RED_HUE_MAX or > RED_HUE_MIN_WRAP
    static constexpr double RED_HUE_MIN_WRAP = 340.0;
    static constexpr double YELLOW_HUE_MIN = 40.0;
    static constexpr double YELLOW_HUE_MAX = 90.0;
    static constexpr double BLUE_HUE_MIN = 190.0;
    static constexpr double BLUE_HUE_MAX = 260.0;

    RollerMech(Pto &pto, pros::Optical &optical_a, pros::Optical &optical_b);

    /// Colour we want the roller to show. RED or BLUE; set from main during init
    void set_target_color(Color color);
    Color get_target_color() const { return target_; }

    /// While true the roller never touches the PTO (lift or intake is using it)
    void set_inhibited(bool inhibited) { inhibited_ = inhibited; }

    /// Disabled, the mech stops any cycle in progress and ignores the sensors
    void set_enabled(bool enabled);
    bool is_enabled() const { return enabled_; }

    /// When true, a roller in view showing the wrong colour shifts the PTO to INTAKE
    /// rather than waiting for the intake to have done it. Off for driver control.
    void set_shifts_pto(bool shifts) { shifts_pto_ = shifts; }

    /// Shift the PTO to INTAKE ahead of reaching a roller, once, so a cycle can start
    /// spinning the moment the roller comes into view instead of waiting SHIFT_TIME_MS.
    /// Happens on the first tick the mech is enabled, not inhibited and allowed to shift
    /// (@ref set_shifts_pto); cleared once the PTO is in INTAKE. One-shot on purpose:
    /// it takes the motors (and the winch hold) off the lift, which the mech otherwise
    /// only does for a roller it can see. A lift command afterwards takes them back.
    void prime_pto() { prime_pending_ = true; }

    State get_state() const { return state_; }
    bool is_spinning() const { return state_ != State::IDLE; }
    /// Sensor @p i (0 = A, 1 = B) sees something within PROXIMITY_THRESHOLD
    bool roller_in_view(int i) const;
    /// Colour currently under sensor @p i (UNKNOWN if hue is outside every band)
    Color read_color(int i) const;
    /// Sensor @p i is locked out after a safety abort (until its roller leaves view)
    bool is_locked_out(int i) const { return sensors_[i].locked_out; }

    /// Call every Config::DT ms, after Intake::update() so the tick's PTO command is final
    void update();

    static const char *color_name(Color c);
    static const char *state_name(State s);

private:
    struct Sensor
    {
        pros::Optical *optical;
        char name;                    ///< 'A' or 'B', for the log
        bool locked_out = false;      ///< after a safety abort; cleared when out of view
        uint32_t locked_at_ms = 0;    ///< when locked_out was set (for LOCKOUT_MAX_MS)
        uint32_t window_start_ms = 0; ///< start of the current FIGHT_WINDOW_MS
        int window_cycles = 0;        ///< cycles started in that window
    };

    /// +1 or -1: SPIN_MV's direction
    static constexpr int spin_sign() { return SPIN_MV < 0 ? -1 : 1; }
    /// Voltage for the current state, already carrying SPIN_MV's sign
    int drive_mv() const;
    /// Stop the motors and go IDLE, logging @p why
    void stop_cycle(const char *why);
    /// Stop the cycle and lock out the sensor that owned it, logging @p why
    void abort_cycle(const char *why);
    /// Sensor @p i sees a roller showing a known colour that is not the target
    bool needs_turning(int i) const;
    /// First sensor that needs turning and is not locked out, or -1
    int sensor_needing_turn() const;
    /// Clear lockouts on sensors whose roller has left view
    void update_lockouts();
    /// Lock out sensor @p i, stamping when (see LOCKOUT_MAX_MS)
    void lock_out(int i);
    /// Count a cycle start against sensor @p i's fight window; false if that locks it out
    bool count_cycle_start(int i);
    /// The cycle state machine; @ref update runs it, then logs
    void update_cycle();
    /// One ROLLERDBG line, while the PTO motors run in INTAKE mode (see class docs)
    void log_debug_state();
    /// One ROLLEROPT line every OPT_LOG_PERIOD_MS, in every state (see class docs)
    void log_optical_state();

    Pto &pto_;
    Sensor sensors_[NUM_SENSORS];
    bool prime_pending_ = false; ///< see prime_pto()
    Color target_ = Color::RED;
    bool inhibited_ = false;
    bool enabled_ = true;
    bool shifts_pto_ = false;
    State state_ = State::IDLE;
    int active_ = -1;                  ///< sensor that owns the current cycle, -1 when IDLE
    uint32_t cycle_start_ms_ = 0;      ///< when this cycle left IDLE
    Color last_color_ = Color::UNKNOWN; ///< last known colour the owning sensor read
    uint32_t last_change_ms_ = 0;      ///< when last_color_ last changed (or the cycle began)
    int color_changes_ = 0;            ///< known-colour changes this cycle
    uint32_t overrun_end_ms_ = 0;      ///< when the overrun ends
    uint32_t last_opt_log_ms_ = 0;     ///< when the last ROLLEROPT line was logged
};

#endif // ROLLER_MECH_HPP
