#ifndef LIFT_HPP
#define LIFT_HPP

#include "pros/motors.hpp"
#include "hardware/pto.hpp"
#include "pros/distance.hpp"
#include "pros/rotation.hpp"
#include <cstdint>

/**
 * @brief Lift + motorised claw.
 *
 *  COMPONENTS
 *   - PTO motors:   the three shared motors that raise the lift when the PTO is in
 *                   LIFT mode (see @ref Pto). The lift claims that mode whenever it
 *                   moves and owns no motor of its own -- when the PTO is in INTAKE
 *                   mode nothing here can move (or hold) the winch.
 *   - Winch rotation sensor: the lift's position reference. Zeroed at the start
 *                   (fully lowered) position in @ref initialize(); every height in
 *                   this class is in winch degrees from there.
 *   - Claw motor:   opens and closes the claw jaws by spinning one way or the other
 *                   (CLAW_DIRECTION sets which; positive = open in this class). There
 *                   are no position targets:
 *                     OPEN   -- runs open at CLAW_OPEN_MV until it stops against its
 *                               stop (CLAW_STALL_MS) or for CLAW_OPEN_MS, then brakes
 *                               and holds where it stopped.
 *                     CLOSED -- runs closed at CLAW_CLOSE_MV for CLAW_CLOSE_MS, then
 *                               keeps squeezing at CLAW_SQUEEZE_MV for as long as it is
 *                               closed, so the piece cannot slip out.
 *                   A move counts as done once its time has passed (an open sooner,
 *                   once it stops moving). The claw starts
 *                   closed.
 *
 *  STARTUP
 *   The lift boots in MATCHLOAD, physically in the matchload pose. The claw starts
 *   closed and holds closed through the first update(), then opens -- unless a
 *   @ref grab has come in, which keeps it closed. The hold is because the auton loop
 *   updates the lift before it reads the route's first action point, and a grab there
 *   should not see the claw start opening for one tick first. The loader sensor only
 *   takes while the claw is open at MATCHLOAD and done moving, with the winch within
 *   LOADER_ARM_TOLERANCE_DEG of the pose. It must read clear at least once before a
 *   reading in range counts (a clear while the claw is still opening counts, since
 *   the piece usually arrives during CLAW_OPEN_MS), and then stay in range until the
 *   claw should close: driving into the piece (@ref set_drive_speed) with each sample
 *   LOADER_APPROACH_DROP_MM closer, LOADER_LEAD_MS before it reaches LOADER_SEAT_MM;
 *   otherwise (and always when stopped) only once it is seated under LOADER_SEATED_MM;
 *   each over LOADER_CONFIRM_SAMPLES sensor samples at least. A jaw left at the edge of
 *   the beam by a short open reads 88-100 mm and can flicker clear, so it is kept out
 *   by distance and by not moving, not by the clear reading. Every claw open, @ref return_home and @ref matchload throws away
 *   the clear reading, so the beam has to clear again after the latest of them.
 *
 *  FIRST-MOVE KICK
 *   The first time after power-on that the lift goes into a state that drives the
 *   winch (any command: a button, a macro, return_home, raise_to, push_down), the
 *   winch first spins DOWN at full voltage (MAX_VOLTAGE, past the MAX_LOWER_MV cap) for
 *   FIRST_MOVE_KICK_MS, counted from when the PTO is in LIFT mode, and only then does
 *   the commanded task start. Once per boot: it does not run again for a later auton or
 *   driver period. The winch sensor is NOT re-zeroed afterwards: it keeps its boot zero
 *   (the matchload pose), so after the kick it reads below zero and every height still
 *   means the same physical place. A return to the pose (MATCHLOAD_SETTLE) drives back
 *   up out of the kick like out of any coast. The state's own timeouts are pushed back by the
 *   kick's length. @ref stop during the kick ends it (it still counts as done). LIFTDBG
 *   shows state=KICK while it runs.
 *
 *  DRIVER MODEL (barebones)
 *   - Hold @ref move_up() every tick -> lift runs at full voltage. On release the
 *     voltage slews to zero over SLEW_STOP_MS so the stop is not a jolt, then the
 *     lift holds where it is. Upward drive is cut at MAX_HEIGHT_DEG regardless.
 *     From MATCHLOAD the first press makes the mode PRIMED on the spot (claw closes).
 *   - Hold @ref hold_down() every tick -> lift runs down (capped at MAX_LOWER_MV) and
 *     stops on release or at MATCHLOAD_HEIGHT_DEG, where the mode goes back to
 *     MATCHLOAD. Every arrival at the pose (held, return_home, matchload) ends in
 *     MATCHLOAD_SETTLE: brake, drive back up out of any coast below the pose, and go
 *     IDLE once the winch has sat within HOME_TOLERANCE_DEG for MATCHLOAD_SETTLE_MS.
 *   - @ref return_home() -> automatic run back to the matchload pose, used by the
 *     macros and auton.
 *
 *  END-EFFECTOR MODEL
 *   - MATCHLOAD: the rest pose, waiting on the loader at MATCHLOAD_HEIGHT_DEG. Claw
 *                OPEN (CLOSED while a grab holds it). The mode the lift boots in, and
 *                the one every return comes back to.
 *   - PRIMED:    holding a piece. Claw CLOSED.
 *   - SCORING:   the score macro. Claw OPEN. Held until the lift is back at MATCHLOAD.
 *
 *  SCORE MACRO (@ref score, one button press while PRIMED)
 *   1. SCORE_DESCEND: still PRIMED, the lift lowers at SCORE_DESCEND_MV until the tower
 *      distance sensor reads under TOWER_DISTANCE_MM.
 *      @ref score_at instead lowers to a given winch height and ignores the tower sensor,
 *      for a goal the sensor cannot be trusted on (the slanted centre goal reads 127-150 mm
 *      and 9999 with the piece still ~490 deg up: boots 0676, 0679).
 *      After SCORE_DESCEND_TIMEOUT_MS without either, it opens the claw where it is.
 *   2. SCORE_UNLOAD: mode -> SCORING. The winch holds and the claw opens, until the
 *      claw reports OPEN and done.
 *   3. SCORE_RELEASE: holds until the tower sensor no longer reads under the threshold
 *      (the robot drove off) and the loader sensor reads over SCORE_CLEAR_LOADER_MM,
 *      then returns to MATCHLOAD. In autonomous it also returns after
 *      SCORE_RELEASE_TIMEOUT_MS, so a sensor that never clears cannot strand the lift.
 *   Any @ref move_up / @ref hold_down / @ref return_home / @ref stop during the macro cancels it.
 *
 *  MATCHLOAD MACRO (@ref matchload, one button press)
 *   1. MATCHLOAD_MOVE: mode -> MATCHLOAD (claw opens) and the cascade runs to
 *      MATCHLOAD_HEIGHT_DEG, then MATCHLOAD_SETTLE, then IDLE. Resting in IDLE in MATCHLOAD keeps the loader
 *      sensor armed, so the cycle re-arms itself after every score. The claw runs a
 *      fresh open even when it is already OPEN (after a score), and so does every
 *      arrival back at MATCHLOAD, so a short open is driven the rest of the way.
 *   2. MATCHLOAD_CLAMP: the loader sensor goes from clear to under LOADER_DISTANCE_MM
 *      (see STARTUP) -> mode PRIMED
 *      (claw closes). The winch holds for CLAW_CLOSE_MS while the claw closes, so the
 *      lift never pulls the piece off the loader before it is gripped.
 *   3. MATCHLOAD_RAISE: the cascade runs up to @ref matchload_prime_height, then IDLE.
 *      @ref score works from here; the lift comes back to MATCHLOAD afterwards.
 *   Cancelled by the same commands as the score macro.
 *   matchload(true) skips step 2 for the next take only: the lift raises on the tick
 *   the loader sensor fires, with the claw closing on the way up. Takes after that
 *   (the auto re-arm after a score) close first again. The fast take is also dropped
 *   by @ref return_home, @ref stop, @ref hold_down and anything that primes the lift.
 *   With @ref set_matchload_claw_closed (driver toggle) the claw waits CLOSED in the
 *   pose instead: the loader takes on the same rules with the claw closed, and the lift
 *   skips step 2 and raises on the tick the sensor fires.
 *
 *  PUSH DOWN (@ref push_down, autonomous action points)
 *   A matchload variant that drives the winch down at full voltage (MAX_LOWER_MV cap)
 *   like a held down button, but with no floor: it does not stop at the matchload pose
 *   and keeps pulling down until another lift command. The mode is MATCHLOAD, so the
 *   claw waits open or closed per @ref set_matchload_claw_closed, the loader sensor takes
 *   on the usual rules (and MATCHLOAD_PUSH_DOWN -> CLAMP/RAISE like IDLE), and
 *   @ref raise_to / the up button prime from it. @ref return_home ends it at the pose
 *   (through MATCHLOAD_SETTLE). It holds the PTO the whole time, so the intake and roller
 *   wait until it ends. It sticks: after a take and score, the return to MATCHLOAD goes
 *   back into the push instead of settling at the pose, until @ref matchload,
 *   @ref return_home or @ref stop.
 *
 *  GRAB (@ref grab, autonomous action points)
 *   Keeps the claw closed while the lift sits in MATCHLOAD, so a route can hold its
 *   preload from the first node without raising. It also disarms the loader sensor,
 *   since the jaws are not open. Cleared by priming, either driver button,
 *   @ref return_home and @ref stop.
 *
 *  HEIGHT MOVES (@ref raise_to, autonomous action points)
 *   Runs the cascade to a commanded winch height and holds it there. From MATCHLOAD the
 *   mode becomes PRIMED first, exactly as the up button does.
 *   Ends at the target, after HEIGHT_TIMEOUT_MS, or once stalled (under HEIGHT_STALL_DEG
 *   over HEIGHT_STALL_MS, after the first HEIGHT_STALL_MIN_MS). Cancelled by the same
 *   commands as the macros, plus either driver button.
 *
 * Call @ref update() every Config::DT ms; nothing moves outside it.
 */
class Lift
{
public:
    enum class State
    {
        IDLE,            ///< holding position, motors braked
        HEIGHT_MOVE,     ///< auton: running to a commanded winch height, then holding there
        RAISING,         ///< driver holding up, full voltage
        SLEWING,         ///< up released, ramping voltage to zero
        LOWERING,        ///< automatic return to the matchload pose (macros / auton)
        LOWERING_HELD,   ///< driver holding down; stops at the matchload pose or on release
        SCORE_DESCEND,   ///< score macro: lowering slowly onto the tower
        SCORE_UNLOAD,    ///< score macro: holding while the claw opens
        SCORE_RELEASE,   ///< score macro: claw open, holding, waiting for the tower to clear
        MATCHLOAD_MOVE,  ///< matchload: running to MATCHLOAD_HEIGHT_DEG
        MATCHLOAD_SETTLE, ///< back at MATCHLOAD: braking, and driving back up out of any coast below the pose
        MATCHLOAD_CLAMP, ///< matchload: piece seen, holding while the claw closes on it
        MATCHLOAD_RAISE, ///< matchload: piece gripped, up to matchload_prime_height() with it
        MATCHLOAD_PUSH_DOWN ///< matchload: winch driven down at full voltage with no floor, loader armed (@ref push_down)
    };

    enum class Mode
    {
        PRIMED,
        SCORING,  ///< claw open on the tower
        MATCHLOAD ///< the rest pose: at MATCHLOAD_HEIGHT_DEG, claw open, waiting on the loader
    };

    /// Claw targets; see "Claw motor" in the class docs for what each one drives
    enum class ClampPos
    {
        CLOSED,
        OPEN
    };

    static constexpr int MAX_VOLTAGE = 12000;
    /// Sign applied to every winch voltage so that positive in this class = up. Flip if
    /// the winch runs the wrong way; leave the motor ports alone since the PTO motors
    /// are shared with the intake.
    static constexpr int WINCH_DIRECTION = -1;
    /// Fastest the winch is allowed to run DOWN, mV (positive number). Applied to every
    /// lowering move, macros included; going up is still allowed MAX_VOLTAGE. TUNE
    static constexpr int MAX_LOWER_MV = 12000;
    /// How long the winch spins down at MAX_VOLTAGE before the lift's first task after
    /// power-on, ms; see "FIRST-MOVE KICK". TUNE
    static constexpr uint32_t FIRST_MOVE_KICK_MS = 200;
    /// Sign applied to every claw voltage so that positive in this class = open. Flip
    /// (to -1) if the claw closes when it should open. TUNE
    static constexpr int CLAW_DIRECTION = 1;
    /// Voltage the claw opens at, mV (positive). TUNE
    static constexpr int CLAW_OPEN_MV = 12000;
    /// Longest the claw spins open before it brakes and holds; an open that stops
    /// against its stop sooner (CLAW_STALL_DEG over CLAW_STALL_MS) is done then. TUNE
    static constexpr uint32_t CLAW_OPEN_MS = 1000;
    /// An open is not judged stalled before this, ms (motor spin-up). TUNE
    static constexpr uint32_t CLAW_OPEN_MIN_MS = 100;
    /// The claw counts as stopped open once it moves less than CLAW_STALL_DEG (motor
    /// degrees) for CLAW_STALL_MS. Longer than the ~50 ms pauses of a slipping claw. TUNE
    static constexpr double CLAW_STALL_DEG = 3.0;
    static constexpr uint32_t CLAW_STALL_MS = 100;
    /// Voltage the claw closes at, mV (positive). TUNE
    static constexpr int CLAW_CLOSE_MV = 12000;
    /// How long the claw closes at CLAW_CLOSE_MV before it drops to CLAW_SQUEEZE_MV and
    /// counts as closed. The matchload macro holds the winch this long. TUNE
    static constexpr uint32_t CLAW_CLOSE_MS = 300;
    /// Voltage the claw keeps closing at while it is closed, mV (positive): enough to
    /// hold a piece, low enough not to cook the motor against it all match. TUNE
    static constexpr int CLAW_SQUEEZE_MV = 12000;
    /// Tower distance reading (mm) under which the lift is "on the tower".
    static constexpr int TOWER_DISTANCE_MM = 180;
    /// Loader distance reading (mm) under which a piece is in the match loader.
    static constexpr int LOADER_DISTANCE_MM = 150;
    /// Consecutive in-range loader ticks a take needs, so a one-tick blip cannot close
    /// the claw. TUNE
    static constexpr int LOADER_CONFIRM_TICKS = 3;
    /// Distinct loader sensor samples in range a take needs too: the sensor updates
    /// about every 33 ms, so LOADER_CONFIRM_TICKS alone is often one sample. TUNE
    static constexpr int LOADER_CONFIRM_SAMPLES = 2;
    /// A loader reading unchanged for this long counts as a fresh sample of the same
    /// distance (a piece sitting still), ms
    static constexpr uint32_t LOADER_SAMPLE_MS = 40;
    /// A reading at or under this (mm) is a piece already seated in the claw: taken
    /// after LOADER_CONFIRM_TICKS whatever the speed.
    static constexpr int LOADER_SEATED_MM = 100;
    /// Driving into a piece: the reading (mm) at which it is seated in the claw.
    /// Drive-through pickups seat at 30-55 mm. TUNE
    static constexpr int LOADER_SEAT_MM = 70;
    static constexpr int LOADER_SEAT_LOW_MM = 70;
    /// Driving into a piece: start closing this long before it reaches LOADER_SEAT_MM,
    /// at the drive speed from @ref set_drive_speed, judged on the second sample in
    /// range (LOADER_CONFIRM_SAMPLES). 110 ms from the first sample seated a piece at
    /// 26 in/s (boot 10232026-70) and 185 ms closed too soon; the second sample comes
    /// ~33 ms later, hence 140. TUNE
    static constexpr double LOADER_LEAD_MS = 140.0;
    /// Under this drive speed (in/s) the robot counts as stopped at the loader and only
    /// a seated piece (LOADER_SEATED_MM) is taken. TUNE
    static constexpr double LOADER_MIN_APPROACH_IN_S = 6.0;
    /// Driving into a piece: each of the last LOADER_APPROACH_SAMPLES samples must be
    /// at least this much closer (mm) than the one before. Field pieces drop 15-35 mm
    /// a sample at 18-26 in/s; a jaw in the beam holds still or wobbles. TUNE
    static constexpr int LOADER_APPROACH_DROP_MM = 8;
    /// Samples (so LOADER_APPROACH_SAMPLES - 1 drops in a row) an arriving take needs. TUNE
    static constexpr int LOADER_APPROACH_SAMPLES = 3;
    /// Loader readings under this (mm) are kept for the approach check, so the drop
    /// into LOADER_DISTANCE_MM counts; pieces show up from ~260 mm
    static constexpr int LOADER_TRACK_MM = 300;
    /// A @ref set_drive_speed older than this counts as zero (trajectory over)
    static constexpr uint32_t DRIVE_SPEED_STALE_MS = 30;
    /// The loader only arms with the winch this close to MATCHLOAD_HEIGHT_DEG. Below the
    /// pose the jaw sweeps through the beam (boot 10212026-32: held lowering coasted to
    /// -50 deg and the jaw read 91-99 mm, taking twice). TUNE
    static constexpr double LOADER_ARM_TOLERANCE_DEG = 15.0;
    /// Score release: the loader sensor must read the robot is far enough
    //// from the goal so that the lift will lower and be clear
    static constexpr int SCORE_CLEAR_LOADER_MM = 150;
    /// Autonomous only: longest SCORE_RELEASE waits for the tower to clear before the
    /// lift returns anyway. Driver control keeps waiting for the sensors. TUNE
    static constexpr uint32_t SCORE_RELEASE_TIMEOUT_MS = 1000;
    /// Descent voltage while the score macro hunts for the tower (negative = down).
    static constexpr int SCORE_DESCEND_MV = -8000;
    /// Default height the matchload pose waits at: the rest pose every return comes back
    /// to, and the floor the down button stops at. The live value is
    /// @ref matchload_height; autonomous uses this one.
    static constexpr double MATCHLOAD_HEIGHT_DEG = 0.0;
    /// Matchload pose height for driver control (opcontrol sets it). TUNE
    static constexpr double DRIVER_MATCHLOAD_HEIGHT_DEG = 0.0;
    /// Default height the matchload macro raises to once the loader sees a piece. The
    /// live value is @ref matchload_prime_height; autonomous uses this one.
    static constexpr double MATCHLOAD_PRIME_HEIGHT_DEG = 100.0;
    /// Matchload raise height for driver control (opcontrol sets it). TUNE
    static constexpr double DRIVER_MATCHLOAD_PRIME_HEIGHT_DEG = 80.0;
    /// How long the post-raise slew takes to bring the voltage to zero
    static constexpr uint32_t SLEW_STOP_MS = 200;
    /// Winch position (deg) at or below which the lift counts as home
    static constexpr double HOME_TOLERANCE_DEG = 5.0;
    /// MATCHLOAD_SETTLE: how long the winch has to stay within HOME_TOLERANCE_DEG of the
    /// matchload pose before the lift goes IDLE. The descent arrives at full speed and
    /// coasted 45-50 deg past the pose on drive(0) (boot 10212026-32). TUNE
    static constexpr uint32_t MATCHLOAD_SETTLE_MS = 100;
    /// Winch position (deg) the lift will not be driven above.
    static constexpr double MAX_HEIGHT_DEG = 2000.0;
    /// How close a move to a height has to get to its target before it holds. TUNE
    static constexpr double HEIGHT_TOLERANCE_DEG = 15.0;
    /// Inside this much of the target a move drops to HEIGHT_APPROACH_MV, so it does
    /// not sail past the tolerance band at full voltage. TUNE
    static constexpr double HEIGHT_APPROACH_DEG = 150.0;
    /// Voltage for the last HEIGHT_APPROACH_DEG of a move to a height (positive). TUNE
    static constexpr int HEIGHT_APPROACH_MV = 6000;
    /// Longest a @ref raise_to move (or the matchload raise) runs before it holds wherever
    /// it got to. A winch that cannot reach its target must not keep the PTO -- and so
    /// the intake -- for the rest of the run.
    static constexpr uint32_t HEIGHT_TIMEOUT_MS = 2500;
    /// A @ref raise_to move counts as stalled (and ends, holding where it is) once the
    /// winch has moved less than HEIGHT_STALL_DEG over HEIGHT_STALL_MS while driven. TUNE
    static constexpr double HEIGHT_STALL_DEG = 2.0;
    static constexpr uint32_t HEIGHT_STALL_MS = 150;
    /// No stall is judged in the first HEIGHT_STALL_MIN_MS of a move (spin-up), ms. TUNE
    static constexpr uint32_t HEIGHT_STALL_MIN_MS = 200;
    /// Longest the score macro's descent (SCORE_DESCEND) runs before the claw opens
    /// wherever the lift got to, ms. Counted from @ref score / @ref score_at. TUNE
    static constexpr uint32_t SCORE_DESCEND_TIMEOUT_MS = 750;

    Lift(pros::Rotation &winch_rotation, pros::Motor &claw_motor,
         pros::Distance &tower_distance_sensor, pros::Distance &loader_distance_sensor,
         Pto &pto);

    /// Zero the winch rotation sensor at the start position (lift fully lowered, in the
    /// matchload pose), start the claw closing and set brake modes. Call once.
    void initialize();

    /// Call every tick while the up button is held
    void move_up();
    /// Call every tick while the down button is held
    void hold_down();
    /// Automatically return the lift to the matchload pose (macros / auton)
    void return_home();
    /// Run the cascade to a winch height (deg above home) and hold there (auton action
    /// points). Primes first if the lift is sat in MATCHLOAD; see class docs.
    void raise_to(double winch_deg);
    /// Cancel any motion and hold
    void stop();

    /// Start the score macro (see class docs). Ignored unless PRIMED
    void score();
    /// The score macro without the tower sensor: lower to @p height_deg (winch deg above
    /// home) and release there. For a goal whose face the sensor misreads, so the macro
    /// can neither fire early nor wait on a reading that never comes. Already at or
    /// below the height, it releases where it is. Route: lift_state = score plus a
    /// lift_height on the same point (Robot::processAction).
    void score_at(double height_deg);
    /// Start the matchload macro (see class docs). Ignored if already running it,
    /// except that @p raise_while_closing still applies. With @p raise_while_closing the
    /// next loader take raises while the claw closes instead of holding CLAW_CLOSE_MS
    /// first; one take only.
    void matchload(bool raise_while_closing = false);
    /// Keep the claw closed in the matchload pose (auton action points). Only honoured
    /// in MATCHLOAD; held until the lift primes, a driver button, @ref return_home or
    /// @ref stop.
    void grab();
    /// Drive the winch down at full voltage in MATCHLOAD with no floor, until the next lift
    /// command or a loader take (auton action points, lift_state = 8 / 9; see class docs).
    /// The claw follows @ref set_matchload_claw_closed, which the caller sets first.
    /// Sticky: every later return to MATCHLOAD (after a score) pushes down again, until
    /// @ref matchload, @ref return_home or @ref stop.
    void push_down();
    /// True while returns to MATCHLOAD go back into @ref push_down
    bool push_down_sticky() const { return push_down_sticky_; }
    /// True while @ref push_down is driving the winch
    bool is_pushing_down() const { return state_ == State::MATCHLOAD_PUSH_DOWN; }
    /// True while @ref push_down runs and the winch is down to the matchload pose (within
    /// HOME_TOLERANCE_DEG): when an auton wait_lift on a push is over
    bool push_down_reached() const;
    /// Open the claw where the lift is (auton action points, lift_state = 7). PRIMED:
    /// opens on the spot like @ref toggle_claw, the winch keeps its height and the claw
    /// stays open until the lift leaves PRIMED. MATCHLOAD: drops a @ref grab and sets
    /// @ref set_matchload_claw_closed (false) without restarting the move. Ignored while
    /// scoring (already open) and while the matchload macro closes on a piece.
    void open_claw();
    /// Move the matchload pose (rest pose, down-button floor, loader arming) to
    /// @p winch_deg. A lift resting at the old pose stays put until the next return or
    /// @ref matchload; the loader stays off until then.
    void set_matchload_height(double winch_deg);
    /// Height the matchload pose currently waits at, deg above home
    double matchload_height() const { return matchload_height_deg_; }
    /// Height the matchload macro raises a taken piece to (MATCHLOAD_RAISE). Applies from
    /// the next raise.
    void set_matchload_prime_height(double winch_deg);
    /// Height the matchload macro currently raises to, deg above home
    double matchload_prime_height() const { return matchload_prime_height_deg_; }
    /// Wait for the loader with the claw closed (true) or open (false, default). Sticky
    /// until set again; flips the claw at once if the lift is resting in MATCHLOAD.
    void set_matchload_claw_closed(bool closed);
    /// True while the matchload pose waits with the claw closed
    bool matchload_claw_closed() const { return matchload_claw_closed_; }
    /// Driver claw button. In MATCHLOAD flips @ref set_matchload_claw_closed; in PRIMED
    /// opens or closes the claw on the spot (an open lasts until the lift leaves
    /// PRIMED). Ignored while scoring and while the matchload macro closes on a piece.
    void toggle_claw();
    /// True while @ref toggle_claw has the claw open in PRIMED
    bool is_primed_claw_open() const { return primed_claw_open_; }
    /// True while @ref grab is holding the claw closed in the matchload pose
    bool is_grabbing() const { return grab_held_; }
    bool is_scoring() const
    {
        return state_ == State::SCORE_DESCEND || state_ == State::SCORE_UNLOAD ||
               state_ == State::SCORE_RELEASE;
    }
    bool is_matchloading() const
    {
        return state_ == State::MATCHLOAD_MOVE || state_ == State::MATCHLOAD_CLAMP ||
               state_ == State::MATCHLOAD_RAISE;
    }
    /// True once the claw has opened on the tower.
    /// SCORE_RELEASE then holds until the tower sensor clears, which only happens when
    /// the robot drives away, so this -- not is_settled() -- is when an auton wait on a
    /// score is over.
    bool score_released() const { return state_ == State::SCORE_RELEASE; }
    /// The robot's forward speed this tick (in/s, either sign), so a take while driving
    /// into a piece can close ahead of it. Call before @ref update(); without a recent
    /// call the lift treats the robot as stopped.
    void set_drive_speed(double in_per_s);
    /// True while any macro (score or matchload) is running
    bool in_macro() const { return is_scoring() || is_matchloading(); }

    void update();

    State state() const { return state_; }
    Mode mode() const { return mode_; }
    static const char *state_name(State s);
    static const char *mode_name(Mode m);
    bool is_busy() const { return state_ != State::IDLE; }
    /// True whenever the lift needs the shared PTO motors: either it is already moving,
    /// or a move_up()/hold_down() has come in this tick that update() has not consumed
    /// yet. Arbitration must inhibit the intake on THIS, not is_busy() -- is_busy() only
    /// turns true once update() has run, which is a tick after the button was read, and
    /// in that tick the intake would still drive the shared motors at full voltage right
    /// before the gearbox shifts under them.
    bool wants_pto() const { return up_requested_ || down_requested_ || is_busy(); }
    bool is_settled() const { return state_ == State::IDLE; }
    bool is_home() const;
    /// True when the lift is at or above MAX_HEIGHT_DEG
    bool is_at_max_height() const;
    /// True while a @ref raise_to move is running
    bool is_moving_to_height() const { return state_ == State::HEIGHT_MOVE; }
    /// Height the running (or last) move to a height was given, deg above home
    double height_target() const { return height_target_deg_; }
    /// Winch rotation sensor, deg from the zeroed start position (positive = up)
    double get_position() const;
    /// Claw motor encoder, deg from where it was tared at boot (closed). Telemetry only;
    /// nothing is controlled on it.
    double get_claw_position() const;
    /// Claw target currently commanded
    ClampPos clamp_target() const { return clamp_target_; }
    static const char *clamp_name(ClampPos p);
    /// True once the current claw move's time (CLAW_OPEN_MS / CLAW_CLOSE_MS) has passed,
    /// or for an open, once the claw has stopped against its stop
    bool clamp_done() const;
    /// Start timing a new claw move (target change or re-open)
    void restart_claw_move();
    /// Once per tick: notice an open that has stopped moving (see CLAW_STALL_MS)
    void track_claw_open();
    /// Once per tick: keep the last LOADER_APPROACH_SAMPLES loader samples under
    /// LOADER_TRACK_MM (oldest first)
    void track_loader_samples();
    /// Tower distance sensor, mm
    int get_tower_distance_mm() const;
    /// Last voltage this class sent to the PTO motors (mV, after WINCH_DIRECTION)
    int last_winch_mv() const { return last_winch_mv_; }
    /// Last voltage sent to the claw (mV, positive = open, before CLAW_DIRECTION)
    int last_claw_mv() const { return last_claw_mv_; }
    /// True when the tower sensor reads a valid value under TOWER_DISTANCE_MM
    bool tower_in_range() const;
    /// Loader distance sensor, mm
    int get_loader_distance_mm() const;
    /// True when the loader sensor reads a valid value under LOADER_DISTANCE_MM
    bool loader_in_range() const;

private:
    void drive(int millivolts);
    /// Brake the PTO motors (only if they are still in LIFT mode) and hold position
    void hold();
    /// Drive toward @p target_deg and return true (motors stopped) once there. A target
    /// at home runs down at full voltage until is_home(); any other target slows to
    /// HEIGHT_APPROACH_MV inside HEIGHT_APPROACH_DEG and stops within
    /// HEIGHT_TOLERANCE_DEG. Stores the target in height_target_deg_ for LIFTDBG.
    bool run_to(double target_deg);
    /// One MATCHLOAD_SETTLE tick: drive up at HEIGHT_APPROACH_MV while the winch is more
    /// than HOME_TOLERANCE_DEG below MATCHLOAD_HEIGHT_DEG, brake otherwise. Returns true
    /// once it has been in the band for MATCHLOAD_SETTLE_MS.
    bool settle_at_matchload();
    /// Loader in range while resting in MATCHLOAD -> take the piece (-> MATCHLOAD_CLAMP).
    /// Called from IDLE, so the sensor stays armed between cycles without the lift
    /// holding the PTO, and from MATCHLOAD_PUSH_DOWN.
    void try_take_from_loader();
    /// Command a claw target, restarting the claw's move clock only when it changes
    void set_clamp(ClampPos pos);
    /// Run the open move again when the claw is already OPEN: an open that came up
    /// short (a score releasing against the goal) leaves a jaw in the loader beam, and
    /// set_clamp() alone would never drive it further. Disarms the loader until done.
    void reopen_claw(const char *why);
    /// Forget the loader's clear reading and confirm count: the next take has to see
    /// clear again. Called whenever an open (re)starts.
    void disarm_loader();
    /// return_home()/matchload(): disarm_loader() unless the loader is armed and reads
    /// clear at this moment, so a piece arriving during the move can still be taken
    void disarm_loader_unless_clear(const char *why);
    /// The state drives the winch (as opposed to braking/holding it); the first such
    /// state after power-on runs the first-move kick
    static bool drives_winch(State s);
    /// One tick of the first-move kick (see "FIRST-MOVE KICK"). Returns true while the
    /// kick owns the winch this tick, so update() skips the state machine; false once it
    /// is done (or not due), and the state's task runs as normal.
    bool first_move_kick();
    /// Claw target the current mode holds
    ClampPos mode_clamp() const;
    /// Set the mode's claw target and drive the claw motor for this tick
    void apply_end_effector();
    /// One flat key=value LIFTDBG line per tick, for tests/log_analysis/lift_parser.py
    void log_debug_state() const;

    pros::Rotation &winch_rotation_;
    pros::Motor &claw_motor_;
    pros::Distance &tower_distance_sensor_;
    pros::Distance &loader_distance_sensor_;
    Pto &pto_;

    State state_ = State::IDLE;
    bool up_requested_ = false;   ///< set by move_up(), consumed by update()
    bool down_requested_ = false; ///< set by hold_down(), consumed by update()
    int slew_mv_ = 0;           ///< current voltage during SLEWING
    Mode mode_ = Mode::MATCHLOAD; ///< boots in MATCHLOAD; see "STARTUP" in the class docs
    double height_target_deg_ = 0;       ///< target of the current move to a height
    double matchload_height_deg_ = MATCHLOAD_HEIGHT_DEG; ///< see @ref set_matchload_height
    double matchload_prime_height_deg_ = MATCHLOAD_PRIME_HEIGHT_DEG; ///< see @ref set_matchload_prime_height
    bool matchload_claw_closed_ = false; ///< see @ref set_matchload_claw_closed
    /// @ref push_down is sticky: LOWERING ends in MATCHLOAD_PUSH_DOWN instead of
    /// MATCHLOAD_SETTLE. Cleared by matchload(), return_home() and stop()
    bool push_down_sticky_ = false;
    /// @ref toggle_claw opened the claw in PRIMED. apply_end_effector() clears it as soon
    /// as the lift leaves PRIMED.
    bool primed_claw_open_ = false;
    double score_at_deg_ = -1.0; ///< score_at() release height; < 0 = normal score (tower sensor)
    uint32_t move_start_ms_ = 0;         ///< pros::millis() when HEIGHT_MOVE / MATCHLOAD_RAISE / MATCHLOAD_SETTLE began
    double height_stall_ref_deg_ = 0.0;  ///< winch position the HEIGHT_MOVE stall window started at
    uint32_t height_stall_ref_ms_ = 0;    ///< pros::millis() the HEIGHT_MOVE stall window started
    uint32_t release_start_ms_ = 0;      ///< pros::millis() when SCORE_RELEASE began
    uint32_t settle_band_ms_ = 0;        ///< pros::millis() the winch entered the settle band; 0 = outside it
    /// @ref grab is holding the claw closed in MATCHLOAD. apply_end_effector() clears it
    /// as soon as the lift primes, so it never outlives the rest pose it was set in.
    bool grab_held_ = false;
    /// The next loader take raises while the claw closes (matchload(true)). Cleared by
    /// that take, and like grab_held_ whenever the lift leaves MATCHLOAD
    bool fast_take_ = false;
    /// The loader has read clear since the claw last finished opening. A take needs this:
    /// the claw's own jaw reads ~100 mm like a piece (boot 1020), but it never reads
    /// clear, while a piece arriving does go clear -> in range. Reset by every open, and
    /// by return_home()/matchload() unless the loader reads clear at that moment.
    bool loader_seen_clear_ = false;
    /// A take was held off for want of a clear reading; logged once per open
    bool unclear_take_logged_ = false;
    /// A take was held off because the winch was off the matchload pose; logged once per open
    bool off_pose_take_logged_ = false;
    /// Consecutive armed ticks the loader has read in range (LOADER_CONFIRM_TICKS)
    int loader_in_range_ticks_ = 0;
    /// Distinct loader samples in the current in-range run (LOADER_CONFIRM_SAMPLES)
    int loader_in_range_samples_ = 0;
    /// Latest loader sample in this run, mm
    int loader_sample_mm_ = 0;
    /// Last LOADER_APPROACH_SAMPLES loader samples under LOADER_TRACK_MM, oldest first
    int loader_track_mm_[LOADER_APPROACH_SAMPLES] = {};
    int loader_track_count_ = 0;     ///< valid entries in loader_track_mm_
    uint32_t loader_track_ms_ = 0;   ///< pros::millis() of the newest entry
    /// pros::millis() of the latest loader sample (LOADER_SAMPLE_MS)
    uint32_t loader_sample_ms_ = 0;
    /// Robot speed toward the loader from @ref set_drive_speed, in/s (magnitude)
    double drive_speed_in_s_ = 0.0;
    /// pros::millis() of the last @ref set_drive_speed
    uint32_t drive_speed_ms_ = 0;
    /// @ref reopen_claw has already re-run the current open; cleared by any claw change
    bool reopened_ = false;
    /// Keeps the claw at its boot position through the first update(); see "STARTUP"
    bool boot_hold_ = true;
    /// Starts CLOSED because initialize() closes the claw; the second update() opens
    /// it unless a grab has come in
    ClampPos clamp_target_ = ClampPos::CLOSED;
    uint32_t clamp_switch_ms_ = 0;      ///< pros::millis() when the claw target last changed
    bool claw_open_stalled_ = false;    ///< the current open has stopped against its stop
    double claw_stall_ref_deg_ = 0.0;   ///< claw position the stall window started at
    uint32_t claw_stall_ref_ms_ = 0;    ///< pros::millis() the stall window started
    int last_winch_mv_ = 0;     ///< for telemetry, see last_winch_mv()
    /// What drive() was last asked for, in this class's convention (positive = up)
    /// rather than the motor's, and captured before the PTO check can zero it. Lets the
    /// LIFTDBG line show a command that never reached the motors; see log_debug_state()
    int last_winch_cmd_mv_ = 0;
    int last_claw_mv_ = 0;       ///< for telemetry, see last_claw_mv()
    bool at_cap_logged_ = false; ///< so the height-cap message prints once, not every tick
    /// The first-move kick has run (or been cut short by stop()); never reset, so it is
    /// once per boot
    bool kick_done_ = false;
    /// The kick is under way (from the first winch-driving state, PTO wait included)
    bool kick_active_ = false;
    uint32_t kick_begin_ms_ = 0;  ///< pros::millis() the kick was triggered (PTO wait included)
    uint32_t kick_spin_ms_ = 0;   ///< pros::millis() the PTO was ready and the spin began; 0 = not yet
};

#endif // LIFT_HPP
