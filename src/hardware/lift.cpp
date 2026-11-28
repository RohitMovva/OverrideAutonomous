#include "hardware/lift.hpp"
#include "config.hpp"
#include "utilities/logger.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "pros/misc.hpp"
#include "pros/rtos.hpp"

const char *Lift::mode_name(Mode m)
{
    switch (m)
    {
    case Mode::PRIMED:    return "PRIMED";
    case Mode::SCORING:   return "SCORING";
    case Mode::MATCHLOAD: return "MATCHLOAD";
    }
    return "?";
}

const char *Lift::clamp_name(ClampPos p)
{
    switch (p)
    {
    case ClampPos::CLOSED: return "CLOSED";
    case ClampPos::OPEN:   return "OPEN";
    }
    return "?";
}

const char *Lift::state_name(State s)
{
    switch (s)
    {
    case State::IDLE:            return "IDLE";
    case State::HEIGHT_MOVE:     return "HEIGHT_MOVE";
    case State::RAISING:         return "RAISING";
    case State::SLEWING:         return "SLEWING";
    case State::LOWERING:        return "LOWERING";
    case State::LOWERING_HELD:   return "LOWERING_HELD";
    case State::SCORE_DESCEND:   return "SCORE_DESCEND";
    case State::SCORE_UNLOAD:    return "SCORE_UNLOAD";
    case State::SCORE_RELEASE:   return "SCORE_RELEASE";
    case State::MATCHLOAD_MOVE:  return "ML_MOVE";
    case State::MATCHLOAD_SETTLE: return "ML_SETTLE";
    case State::MATCHLOAD_CLAMP: return "ML_CLAMP";
    case State::MATCHLOAD_RAISE: return "ML_RAISE";
    case State::MATCHLOAD_PUSH_DOWN: return "ML_PUSH_DOWN";
    }
    return "?";
}

Lift::Lift(pros::Rotation &winch_rotation, pros::Motor &claw_motor,
           pros::Distance &tower_distance_sensor, pros::Distance &loader_distance_sensor,
           Pto &pto)
    : winch_rotation_(winch_rotation), claw_motor_(claw_motor),
      tower_distance_sensor_(tower_distance_sensor),
      loader_distance_sensor_(loader_distance_sensor), pto_(pto)
{
}

void Lift::initialize()
{
    winch_rotation_.set_data_rate(5);
    winch_rotation_.reset_position();
    claw_motor_.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    claw_motor_.tare_position();
    // HOLD so the claw stays put where an open move brakes it
    claw_motor_.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    // The claw starts closed and holds through the first update(); see "STARTUP"
    clamp_target_ = ClampPos::CLOSED;
    clamp_switch_ms_ = pros::millis();
    boot_hold_ = true;
    mode_ = Mode::MATCHLOAD;
    pto_.motors().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    Logger::getInstance()->log("Lift initialized (home = %.1f deg)", get_position());
}

void Lift::move_up()
{
    up_requested_ = true;
    grab_held_ = false;
}

void Lift::hold_down()
{
    down_requested_ = true;
    grab_held_ = false;
    fast_take_ = false;
}

void Lift::return_home()
{
    if (push_down_sticky_)
        Logger::getInstance()->log("Lift push down: off (return_home)");
    push_down_sticky_ = false;
    grab_held_ = false;
    fast_take_ = false;
    // A route asks for home on the way to a pickup: the take has to see the beam go
    // clear -> blocked after this, not on a clear reading from long before (boot
    // 10212026-2: armed at 6.0 s, then something on the robot sat in the beam from
    // 6.25 s and closed the claw at 9.26 s, before the route's matchload at 9.67 s)
    disarm_loader_unless_clear("return_home");
    if (state_ == State::LOWERING || state_ == State::MATCHLOAD_SETTLE)
        return;
    if (in_macro())
        Logger::getInstance()->log("Lift macro cancelled by return_home");
    state_ = State::LOWERING;
    up_requested_ = false;
    Logger::getInstance()->log("Lift returning to MATCHLOAD (%.1f deg) from %.1f deg",
                               matchload_height_deg_, get_position());
}

void Lift::raise_to(double winch_deg)
{
    const double target = std::clamp(winch_deg, 0.0, MAX_HEIGHT_DEG);
    if (target <= HOME_TOLERANCE_DEG)
    {
        Logger::getInstance()->log("Lift raise_to %.1f deg is home, returning home instead", target);
        return_home();
        return;
    }
    if (in_macro())
        Logger::getInstance()->log("Lift macro cancelled by raise_to");
    up_requested_ = false;
    down_requested_ = false;
    // Same as a driver prime: hold the piece
    if (mode_ == Mode::MATCHLOAD)
        mode_ = Mode::PRIMED;
    height_target_deg_ = target;
    state_ = State::HEIGHT_MOVE;
    move_start_ms_ = pros::millis();
    Logger::getInstance()->log("Lift raise to %.1f deg from %.1f deg", target, get_position());
}

void Lift::score()
{
    if (mode_ != Mode::PRIMED)
    {
        Logger::getInstance()->log("Lift score ignored: mode is %s", mode_name(mode_));
        return;
    }
    if (is_scoring())
        return;
    if (is_matchloading())
        Logger::getInstance()->log("Lift matchload macro cancelled by score");
    // Still PRIMED (claw closed, piece held) on the way down; SCORING only starts once the
    // tower is seen in SCORE_DESCEND
    state_ = State::SCORE_DESCEND;
    score_at_deg_ = -1.0;
    up_requested_ = false;
    move_start_ms_ = pros::millis();
    Logger::getInstance()->log("Lift score macro: descending from %.1f deg (tower=%d mm)",
                               get_position(), get_tower_distance_mm());
}

void Lift::score_at(double height_deg)
{
    if (mode_ != Mode::PRIMED)
    {
        Logger::getInstance()->log("Lift score ignored: mode is %s", mode_name(mode_));
        return;
    }
    if (is_scoring())
        return;
    if (is_matchloading())
        Logger::getInstance()->log("Lift matchload macro cancelled by score");
    state_ = State::SCORE_DESCEND;
    score_at_deg_ = std::max(height_deg, 0.0);
    up_requested_ = false;
    move_start_ms_ = pros::millis();
    Logger::getInstance()->log("Lift score macro: descending from %.1f to %.1f deg, tower sensor ignored (tower=%d mm)",
                               get_position(), score_at_deg_, get_tower_distance_mm());
}

void Lift::matchload(bool raise_while_closing)
{
    if (raise_while_closing != fast_take_)
        Logger::getInstance()->log("Lift matchload: next take %s", raise_while_closing
                                   ? "raises while the claw closes" : "closes the claw first");
    fast_take_ = raise_while_closing;
    if (push_down_sticky_)
        Logger::getInstance()->log("Lift push down: off (matchload)");
    push_down_sticky_ = false;
    // As return_home(): only a clear -> blocked change after this command takes
    disarm_loader_unless_clear("matchload");
    if (is_matchloading())
        return;
    if (is_scoring())
        Logger::getInstance()->log("Lift score macro cancelled by matchload");
    up_requested_ = false;
    grab_held_ = false;
    mode_ = Mode::MATCHLOAD;
    state_ = State::MATCHLOAD_MOVE;
    Logger::getInstance()->log("Lift matchload macro: moving %.1f -> %.1f deg",
                               get_position(), matchload_height_deg_);
    reopen_claw("matchload");
}

void Lift::grab()
{
    if (mode_ != Mode::MATCHLOAD)
    {
        // PRIMED and SCORING already decide the claw for themselves
        Logger::getInstance()->log("Lift grab ignored: mode is %s", mode_name(mode_));
        return;
    }
    if (grab_held_)
        return;
    grab_held_ = true;
    Logger::getInstance()->log("Lift grab: holding claw closed in %s at %.1f deg",
                               mode_name(mode_), get_position());
}

void Lift::push_down()
{
    // Sticky: the return after the next score comes back into the push (LOWERING)
    push_down_sticky_ = true;
    fast_take_ = false;
    grab_held_ = false;
    // As matchload(): only a clear -> blocked change after this command takes
    disarm_loader_unless_clear("push_down");
    if (state_ == State::MATCHLOAD_PUSH_DOWN)
        return;
    if (in_macro())
        Logger::getInstance()->log("Lift macro cancelled by push_down");
    up_requested_ = false;
    down_requested_ = false;
    mode_ = Mode::MATCHLOAD;
    state_ = State::MATCHLOAD_PUSH_DOWN;
    height_target_deg_ = matchload_height_deg_;
    Logger::getInstance()->log("Lift push down: full voltage down from %.1f deg, claw %s",
                               get_position(), matchload_claw_closed_ ? "CLOSED" : "OPEN");
    if (!matchload_claw_closed_)
        reopen_claw("push_down");
}

bool Lift::push_down_reached() const
{
    return is_pushing_down() && get_position() <= matchload_height_deg_ + HOME_TOLERANCE_DEG;
}

void Lift::open_claw()
{
    switch (mode_)
    {
    case Mode::MATCHLOAD:
        if (grab_held_)
            Logger::getInstance()->log("Lift open claw: grab released at %.1f deg", get_position());
        grab_held_ = false;
        set_matchload_claw_closed(false);
        break;
    case Mode::PRIMED:
        // MATCHLOAD_CLAMP waits for the close to finish; opening under it would stall it
        if (state_ == State::MATCHLOAD_CLAMP)
        {
            Logger::getInstance()->log("Lift open claw ignored: matchload closing on a piece");
            return;
        }
        if (primed_claw_open_)
            return;
        primed_claw_open_ = true;
        Logger::getInstance()->log("Lift open claw: PRIMED claw -> OPEN at %.1f deg", get_position());
        break;
    default:
        Logger::getInstance()->log("Lift open claw ignored: mode is %s", mode_name(mode_));
        break;
    }
}

void Lift::set_matchload_height(double winch_deg)
{
    const double height = std::clamp(winch_deg, 0.0, MAX_HEIGHT_DEG);
    if (height == matchload_height_deg_)
        return;
    Logger::getInstance()->log("Lift matchload height %.1f -> %.1f deg (winch at %.1f deg)",
                               matchload_height_deg_, height, get_position());
    matchload_height_deg_ = height;
}

void Lift::set_matchload_prime_height(double winch_deg)
{
    const double height = std::clamp(winch_deg, 0.0, MAX_HEIGHT_DEG);
    if (height == matchload_prime_height_deg_)
        return;
    Logger::getInstance()->log("Lift matchload raise height %.1f -> %.1f deg",
                               matchload_prime_height_deg_, height);
    matchload_prime_height_deg_ = height;
}

void Lift::set_matchload_claw_closed(bool closed)
{
    if (closed == matchload_claw_closed_)
        return;
    matchload_claw_closed_ = closed;
    Logger::getInstance()->log("Lift matchload claw -> %s", closed ? "CLOSED" : "OPEN");
}

void Lift::toggle_claw()
{
    switch (mode_)
    {
    case Mode::MATCHLOAD:
        set_matchload_claw_closed(!matchload_claw_closed_);
        break;
    case Mode::PRIMED:
        // MATCHLOAD_CLAMP waits for the close to finish; opening under it would stall it
        if (state_ == State::MATCHLOAD_CLAMP)
        {
            Logger::getInstance()->log("Lift claw toggle ignored: matchload closing on a piece");
            return;
        }
        primed_claw_open_ = !primed_claw_open_;
        Logger::getInstance()->log("Lift PRIMED claw -> %s", primed_claw_open_ ? "OPEN" : "CLOSED");
        break;
    default:
        Logger::getInstance()->log("Lift claw toggle ignored: mode is %s", mode_name(mode_));
        break;
    }
}

void Lift::stop()
{
    if (kick_active_)
    {
        // Still once per boot: a stop mid-kick uses it up
        kick_active_ = false;
        kick_done_ = true;
        Logger::getInstance()->log("Lift first-move kick cut short by stop at %.1f deg", get_position());
    }
    push_down_sticky_ = false;
    grab_held_ = false;
    fast_take_ = false;
    if (in_macro())
        Logger::getInstance()->log("Lift macro cancelled by stop");
    state_ = State::IDLE;
    up_requested_ = false;
    down_requested_ = false;
    slew_mv_ = 0;
    hold(); // stop() can be called outside update(), so cut the motors right now
}

void Lift::hold()
{
    last_winch_mv_ = 0;
    last_winch_cmd_mv_ = 0;
    // Brake (not coast) so the HOLD brake mode actually engages against the load --
    // otherwise the motors keep whatever they were last told (this is what let a
    // released L2 keep winding the lift down). Only ours while the PTO is in LIFT mode;
    // in INTAKE mode the same motors belong to the intake, so leave them alone.
    if (pto_.mode() == Pto::Mode::LIFT)
        pto_.stop();
}

bool Lift::is_home() const
{
    return get_position() <= HOME_TOLERANCE_DEG;
}

bool Lift::is_at_max_height() const
{
    return get_position() >= MAX_HEIGHT_DEG;
}

double Lift::get_position() const
{
    // Rotation sensor reports centidegrees
    return winch_rotation_.get_position() / 100.0;
}

double Lift::get_claw_position() const
{
    return claw_motor_.get_position();
}

bool Lift::clamp_done() const
{
    // An open is done as soon as the claw sits still against its stop; CLAW_OPEN_MS is
    // only the cap. A timed-only open drove 12 V into an already-open claw for a full
    // second and kept the take blocked while a piece slid in and out at 65-99 mm (boot
    // 10232026-88, 12.59-13.59 s)
    if (clamp_target_ == ClampPos::OPEN && claw_open_stalled_)
        return true;
    const uint32_t move_ms = clamp_target_ == ClampPos::OPEN ? CLAW_OPEN_MS : CLAW_CLOSE_MS;
    return pros::millis() - clamp_switch_ms_ >= move_ms;
}

void Lift::restart_claw_move()
{
    clamp_switch_ms_ = pros::millis();
    claw_open_stalled_ = false;
    claw_stall_ref_deg_ = get_claw_position();
    claw_stall_ref_ms_ = clamp_switch_ms_;
}

void Lift::track_loader_samples()
{
    // Every tick, not only while a take is armed: the drop from out of range into it
    // is part of telling a piece coming in from a jaw that wobbles in the beam
    const int d = get_loader_distance_mm();
    const uint32_t now = pros::millis();
    if (d <= 0 || d >= LOADER_TRACK_MM)
    {
        loader_track_count_ = 0;
        return;
    }
    const int newest = loader_track_mm_[LOADER_APPROACH_SAMPLES - 1];
    if (loader_track_count_ > 0 && d == newest && now - loader_track_ms_ < LOADER_SAMPLE_MS)
        return;
    for (int i = 1; i < LOADER_APPROACH_SAMPLES; ++i)
        loader_track_mm_[i - 1] = loader_track_mm_[i];
    loader_track_mm_[LOADER_APPROACH_SAMPLES - 1] = d;
    loader_track_ms_ = now;
    loader_track_count_ = std::min(loader_track_count_ + 1, LOADER_APPROACH_SAMPLES);
}

void Lift::track_claw_open()
{
    if (clamp_target_ != ClampPos::OPEN || claw_open_stalled_)
        return;
    const uint32_t now = pros::millis();
    const double pos = get_claw_position();
    // Not in the first CLAW_OPEN_MIN_MS (the motor is still spinning up), and not on a
    // pause shorter than CLAW_STALL_MS: a slipping claw stops for up to ~50 ms mid-open
    // (boot 10232026-82)
    if (now - clamp_switch_ms_ < CLAW_OPEN_MIN_MS || std::fabs(pos - claw_stall_ref_deg_) > CLAW_STALL_DEG)
    {
        claw_stall_ref_deg_ = pos;
        claw_stall_ref_ms_ = now;
        return;
    }
    if (now - claw_stall_ref_ms_ < CLAW_STALL_MS || now - clamp_switch_ms_ >= CLAW_OPEN_MS)
        return;
    claw_open_stalled_ = true;
    Logger::getInstance()->log("Lift claw open: stopped at %.1f deg after %u ms -> done",
                               pos, now - clamp_switch_ms_);
}

int Lift::get_tower_distance_mm() const
{
    return tower_distance_sensor_.get_distance();
}

bool Lift::tower_in_range() const
{
    // 9999 = nothing in view, negative = sensor error; neither counts as "on the tower"
    const int d = get_tower_distance_mm();
    return d > 0 && d < TOWER_DISTANCE_MM;
}

int Lift::get_loader_distance_mm() const
{
    return loader_distance_sensor_.get_distance();
}

bool Lift::loader_in_range() const
{
    // Same reading rules as the tower sensor: 9999 = nothing in view, negative = error
    const int d = get_loader_distance_mm();
    return d > 0 && d < LOADER_DISTANCE_MM;
}

void Lift::drive(int millivolts)
{
    // Soft upper limit: never push upward once at the cap (downward is always allowed)
    const bool capped = millivolts > 0 && is_at_max_height();
    if (capped && !at_cap_logged_)
        Logger::getInstance()->log("Lift at max height (%.1f deg), upward drive cut", get_position());
    at_cap_logged_ = capped;
    if (capped)
        millivolts = 0;
    // Downward speed cap: gravity is already helping, so the winch never needs full
    // voltage to lower and a string gets unspooled quicker than gravity making it get unspooled/tangeled
    millivolts = std::max(millivolts, -MAX_LOWER_MV);
    // What the state machine actually asked for, after both limits but before the PTO
    // check below can throw it away. LIFTDBG carries this rather than what reached the
    // motors, so a command lost to the PTO shows as mv!=0 with own=0 instead of looking
    // like a tick where nothing was asked for. Both caps are above it so the line never
    // reports a voltage the winch was never going to be allowed.
    last_winch_cmd_mv_ = millivolts;
    // Every winch motor lives on the PTO now, so nothing moves unless we own it
    if (!pto_.is_ready(Pto::Mode::LIFT))
        millivolts = 0;
    const int winch_mv = WINCH_DIRECTION * millivolts;
    last_winch_mv_ = winch_mv;
    pto_.run(Pto::Mode::LIFT, winch_mv);
}

bool Lift::run_to(double target_deg)
{
    pto_.request(Pto::Mode::LIFT);
    height_target_deg_ = target_deg;
    if (target_deg <= HOME_TOLERANCE_DEG)
    {
        // Home: full speed down (capped in drive()) until the sensor says we are there
        if (is_home())
        {
            drive(0);
            return true;
        }
        drive(-MAX_VOLTAGE);
        return false;
    }
    const double error = target_deg - get_position();
    if (std::fabs(error) <= HEIGHT_TOLERANCE_DEG)
    {
        drive(0);
        return true;
    }
    const int mv = std::fabs(error) <= HEIGHT_APPROACH_DEG ? HEIGHT_APPROACH_MV : MAX_VOLTAGE;
    drive(error > 0 ? mv : -mv);
    return false;
}

bool Lift::drives_winch(State s)
{
    switch (s)
    {
    case State::IDLE:
    case State::SCORE_UNLOAD:
    case State::SCORE_RELEASE:
    case State::MATCHLOAD_CLAMP:
        return false; // these only brake / hold the winch
    default:
        return true;
    }
}

bool Lift::first_move_kick()
{
    if (kick_done_)
        return false;
    if (!kick_active_)
    {
        if (!drives_winch(state_))
            return false;
        kick_active_ = true;
        kick_begin_ms_ = pros::millis();
        kick_spin_ms_ = 0;
        Logger::getInstance()->log("Lift first move (%s at %.1f deg): spinning down at %d mV for %u ms first",
                                   state_name(state_), get_position(), MAX_VOLTAGE,
                                   static_cast<unsigned>(FIRST_MOVE_KICK_MS));
    }
    const uint32_t now = pros::millis();
    pto_.request(Pto::Mode::LIFT);
    // Same bookkeeping as drive(), minus the MAX_LOWER_MV cap: the kick is full voltage
    last_winch_cmd_mv_ = -MAX_VOLTAGE;
    if (!pto_.is_ready(Pto::Mode::LIFT))
    {
        // The 0.3 s starts once the motors are ours, so a PTO shift cannot eat it
        last_winch_mv_ = 0;
        pto_.run(Pto::Mode::LIFT, 0);
        return true;
    }
    if (kick_spin_ms_ == 0)
        kick_spin_ms_ = now;
    if (now - kick_spin_ms_ < FIRST_MOVE_KICK_MS)
    {
        const int winch_mv = WINCH_DIRECTION * -MAX_VOLTAGE;
        last_winch_mv_ = winch_mv;
        pto_.run(Pto::Mode::LIFT, winch_mv);
        return true;
    }
    kick_active_ = false;
    kick_done_ = true;
    // The task starts now, so its timeout should not count the kick
    move_start_ms_ += now - kick_begin_ms_;
    Logger::getInstance()->log("Lift first-move kick done at %.1f deg (%u ms incl. PTO wait) -> %s",
                               get_position(), static_cast<unsigned>(now - kick_begin_ms_),
                               state_name(state_));
    return false;
}

bool Lift::settle_at_matchload()
{
    pto_.request(Pto::Mode::LIFT);
    height_target_deg_ = matchload_height_deg_;
    if (get_position() < matchload_height_deg_ - HOME_TOLERANCE_DEG)
    {
        settle_band_ms_ = 0;
        drive(HEIGHT_APPROACH_MV);
        return false;
    }
    // Brake rather than drive(0): drive(0) is what let the descent coast 50 deg on
    hold();
    if (settle_band_ms_ == 0)
        settle_band_ms_ = pros::millis();
    return pros::millis() - settle_band_ms_ >= MATCHLOAD_SETTLE_MS;
}

// One flat, greppable key=value line per tick: mode, state, who owns the PTO, target
// vs. actual vs. command for the winch, and the claw target, encoder and voltage.
// Prefixed "LIFTDBG" so tests/log_analysis/lift_parser.py can pick it out of the drive
// loop's chatter.
//
// Cheap enough for the 10 ms tick: Logger::log() only pushes onto a queue, and a
// background task does the SD write.
//
// Winch angles are winch motor deg. mV are motor millivolts -- the winch's in this
// class's convention (positive = up), so it agrees in sign with the err beside it
// rather than with what the motor was handed, and it is what drive() was asked for
// rather than what survived the PTO check. The claw's are positive = open, before
// CLAW_DIRECTION, and 0 once an open has braked. tower is the raw sensor read, where
// 9999 means nothing in view. own=0 means the winch is being commanded but the PTO is
// not ours yet, which is the one way drive() goes silently nowhere. WINCH tgt only
// means anything while a move to a height is running; elsewhere it is whatever the last
// one asked for and the err beside it is noise.
void Lift::log_debug_state() const
{
    const double winch = get_position();
    Logger::getInstance()->log(
        "LIFTDBG mode=%s state=%s pto=%s own=%d home=%d tower=%d loader=%d "
        "| WINCH tgt=%.1f act=%.1f err=%.1f mv=%d "
        "| CLAMP tgt=%s act=%.1f mv=%d done=%d",
        mode_name(mode_), kick_active_ ? "KICK" : state_name(state_),
        pto_.mode() == Pto::Mode::INTAKE ? "INTAKE" : "LIFT",
        pto_.is_ready(Pto::Mode::LIFT) ? 1 : 0, is_home() ? 1 : 0, get_tower_distance_mm(),
        get_loader_distance_mm(),
        height_target_deg_, winch, height_target_deg_ - winch, last_winch_cmd_mv_,
        clamp_name(clamp_target_), get_claw_position(), last_claw_mv_, clamp_done() ? 1 : 0);
}

void Lift::update()
{
    track_claw_open();
    track_loader_samples();
    // Up button wins over everything else while it is held
    if (up_requested_)
    {
        if (in_macro())
            Logger::getInstance()->log("Lift macro cancelled by move_up");
        if (mode_ == Mode::MATCHLOAD)
        {
            // First press from the rest pose: the piece is held from here on
            mode_ = Mode::PRIMED;
            Logger::getInstance()->log("Lift PRIMED from MATCHLOAD at %.1f deg", get_position());
        }
        if (state_ != State::RAISING)
            Logger::getInstance()->log("Lift raising from %.1f deg", get_position());
        state_ = State::RAISING;
    }
    else if (down_requested_)
    {
        if (in_macro())
            Logger::getInstance()->log("Lift macro cancelled by hold_down");
        if (state_ != State::LOWERING_HELD)
            Logger::getInstance()->log("Lift lowering (held) from %.1f deg", get_position());
        state_ = State::LOWERING_HELD;
    }
    else if (state_ == State::RAISING)
    {
        // Button just released: start the slew from full voltage
        state_ = State::SLEWING;
        slew_mv_ = MAX_VOLTAGE;
    }
    else if (state_ == State::LOWERING_HELD)
    {
        if (mode_ == Mode::MATCHLOAD)
        {
            // Released at the bottom: finish at the pose, not wherever the coast ended
            state_ = State::MATCHLOAD_SETTLE;
            settle_band_ms_ = 0;
            move_start_ms_ = pros::millis();
        }
        else
        {
            state_ = State::IDLE;
            Logger::getInstance()->log("Lift holding at %.1f deg", get_position());
        }
    }
    up_requested_ = false;
    down_requested_ = false;

    const int slew_step = static_cast<int>(MAX_VOLTAGE * Config::DT / SLEW_STOP_MS);

    // First winch move since power-on: spin down first, then the task (once per boot)
    if (first_move_kick())
    {
        apply_end_effector();
        log_debug_state();
        return;
    }

    switch (state_)
    {
    case State::HEIGHT_MOVE:
    {
        const uint32_t now = pros::millis();
        const bool timed_out = now - move_start_ms_ >= HEIGHT_TIMEOUT_MS;
        const bool arrived = run_to(height_target_deg_);
        // Stall: the winch is being driven but has moved under HEIGHT_STALL_DEG for
        // HEIGHT_STALL_MS -- resting on the goal short of the target (boot 11132026-20:
        // 1.8 s at 27.6 deg pushing for 6.0), or too weak to lift the piece on the
        // approach voltage (boot 11132026-18: 1.2 s at 364 deg going for 500). The
        // window restarts through the spin-up (HEIGHT_STALL_MIN_MS) and whenever the
        // winch moves HEIGHT_STALL_DEG.
        const double pos = get_position();
        bool stalled = false;
        if (now - move_start_ms_ < HEIGHT_STALL_MIN_MS ||
            std::fabs(pos - height_stall_ref_deg_) >= HEIGHT_STALL_DEG)
        {
            height_stall_ref_deg_ = pos;
            height_stall_ref_ms_ = now;
        }
        else if (now - height_stall_ref_ms_ >= HEIGHT_STALL_MS)
        {
            stalled = true;
        }
        if (arrived || timed_out || stalled)
        {
            drive(0);
            state_ = State::IDLE;
            Logger::getInstance()->log("Lift height move %s at %.1f deg (target %.1f)",
                                       arrived ? "done" : stalled ? "stalled" : "timed out",
                                       pos, height_target_deg_);
        }
        break;
    }

    case State::RAISING:
        pto_.request(Pto::Mode::LIFT);
        drive(MAX_VOLTAGE);
        break;

    case State::SLEWING:
        slew_mv_ = std::max(0, slew_mv_ - slew_step);
        drive(slew_mv_);
        if (slew_mv_ == 0)
        {
            state_ = State::IDLE;
            Logger::getInstance()->log("Lift holding at %.1f deg", get_position());
        }
        break;

    case State::LOWERING:
        if (push_down_sticky_ && is_home())
        {
            // Push down sticks: back into the push rather than settling at the pose
            mode_ = Mode::MATCHLOAD;
            state_ = State::MATCHLOAD_PUSH_DOWN;
            height_target_deg_ = matchload_height_deg_;
            Logger::getInstance()->log("Lift back at %.1f deg -> MATCHLOAD, pushing down again", get_position());
            reopen_claw("back at MATCHLOAD");
            drive(-MAX_VOLTAGE);
            try_take_from_loader();
        }
        else if (run_to(matchload_height_deg_))
        {
            mode_ = Mode::MATCHLOAD;
            state_ = State::MATCHLOAD_SETTLE;
            settle_band_ms_ = 0;
            move_start_ms_ = pros::millis();
            Logger::getInstance()->log("Lift back at %.1f deg -> MATCHLOAD", get_position());
            reopen_claw("back at MATCHLOAD");
        }
        break;

    case State::LOWERING_HELD:
        // Held down stops at the matchload pose, which is where the mode goes back to
        pto_.request(Pto::Mode::LIFT);
        if (get_position() <= matchload_height_deg_ + HOME_TOLERANCE_DEG)
        {
            // Holding the button at the bottom keeps the lift at the pose
            settle_at_matchload();
            if (mode_ != Mode::MATCHLOAD)
            {
                mode_ = Mode::MATCHLOAD;
                Logger::getInstance()->log("Lift back at %.1f deg -> MATCHLOAD", get_position());
                reopen_claw("back at MATCHLOAD");
            }
        }
        else
        {
            drive(-MAX_VOLTAGE); // capped to MAX_LOWER_MV in drive()
        }
        break;

    case State::SCORE_DESCEND:
    {
        pto_.request(Pto::Mode::LIFT);
        // score_at(): the height decides, not the sensor. Home counts as arrived too,
        // so a height below what the lift can reach still releases instead of stalling.
        const bool at_height = score_at_deg_ >= 0.0 &&
                               (get_position() <= score_at_deg_ || is_home());
        // A descent that never sees the tower (or its height) releases anyway, so a
        // score cannot hold the lift -- and the route's wait_lift -- for long
        const bool timed_out = pros::millis() - move_start_ms_ >= SCORE_DESCEND_TIMEOUT_MS;
        if (timed_out && !(score_at_deg_ < 0.0 ? tower_in_range() : at_height))
        {
            mode_ = Mode::SCORING;
            state_ = State::SCORE_UNLOAD;
            drive(0);
            Logger::getInstance()->log("Lift score macro: descent timed out after %u ms at %.1f deg (tower=%d mm) -> opening claw",
                                       static_cast<unsigned>(SCORE_DESCEND_TIMEOUT_MS),
                                       get_position(), get_tower_distance_mm());
        }
        else if (score_at_deg_ < 0.0 ? tower_in_range() : at_height)
        {
            // On the tower: the claw opens to let the piece go. No climb; the winch
            // just holds.
            mode_ = Mode::SCORING;
            state_ = State::SCORE_UNLOAD;
            drive(0);
            if (score_at_deg_ < 0.0)
                Logger::getInstance()->log("Lift score macro: on tower at %.1f deg (%d mm) -> opening claw",
                                           get_position(), get_tower_distance_mm());
            else
                Logger::getInstance()->log("Lift score macro: at %.1f deg (target %.1f, tower=%d mm ignored) -> opening claw",
                                           get_position(), score_at_deg_, get_tower_distance_mm());
        }
        else
        {
            // Never drive below home while hunting for the tower
            drive(is_home() ? 0 : SCORE_DESCEND_MV);
        }
        break;
    }

    case State::SCORE_UNLOAD:
        pto_.request(Pto::Mode::LIFT);
        hold();
        // apply_end_effector() set OPEN on the tick the mode became SCORING
        if (clamp_target_ == ClampPos::OPEN && clamp_done())
        {
            state_ = State::SCORE_RELEASE;
            release_start_ms_ = pros::millis();
            Logger::getInstance()->log("Lift score macro: claw open at %.1f deg -> released",
                                       get_position());
        }
        break;

    case State::SCORE_RELEASE:
        hold();
        if (!tower_in_range() && get_loader_distance_mm() > SCORE_CLEAR_LOADER_MM)
        {
            state_ = State::LOWERING;
            Logger::getInstance()->log("Lift score macro: tower cleared (tower=%d mm, loader=%d mm) -> returning to MATCHLOAD",
                                       get_tower_distance_mm(), get_loader_distance_mm());
        }
        else if (pros::competition::is_autonomous() &&
                 pros::millis() - release_start_ms_ >= SCORE_RELEASE_TIMEOUT_MS)
        {
            // A sensor that never clears must not strand the lift up for the rest of a route
            state_ = State::LOWERING;
            Logger::getInstance()->log("Lift score macro: release timed out after %u ms (tower=%d mm, loader=%d mm) -> returning to MATCHLOAD",
                                       static_cast<unsigned>(SCORE_RELEASE_TIMEOUT_MS),
                                       get_tower_distance_mm(), get_loader_distance_mm());
        }
        break;

    case State::MATCHLOAD_MOVE:
        if (run_to(matchload_height_deg_))
        {
            state_ = State::MATCHLOAD_SETTLE;
            settle_band_ms_ = 0;
            move_start_ms_ = pros::millis();
        }
        break;

    case State::MATCHLOAD_SETTLE:
    {
        // A winch that cannot climb back must not keep the PTO from the intake
        const bool timed_out = pros::millis() - move_start_ms_ >= HEIGHT_TIMEOUT_MS;
        if (settle_at_matchload() || timed_out)
        {
            hold();
            state_ = State::IDLE;
            Logger::getInstance()->log("Lift %s at %.1f deg, waiting on the loader",
                                       timed_out ? "settle timed out" : "settled at MATCHLOAD",
                                       get_position());
        }
        break;
    }

    case State::MATCHLOAD_CLAMP:
        // apply_end_effector() set CLOSED on the tick the mode became PRIMED
        hold();
        if (clamp_target_ == ClampPos::CLOSED && clamp_done())
        {
            state_ = State::MATCHLOAD_RAISE;
            move_start_ms_ = pros::millis();
            Logger::getInstance()->log("Lift matchload: claw closed -> raising to %.1f deg",
                                       matchload_prime_height_deg_);
        }
        break;

    case State::MATCHLOAD_RAISE:
    {
        const bool timed_out = pros::millis() - move_start_ms_ >= HEIGHT_TIMEOUT_MS;
        if (run_to(matchload_prime_height_deg_) || timed_out)
        {
            drive(0);
            state_ = State::IDLE;
            Logger::getInstance()->log("Lift matchload macro: PRIMED at %.1f deg%s", get_position(),
                                       timed_out ? " (timed out)" : "");
        }
        break;
    }

    case State::MATCHLOAD_PUSH_DOWN:
        // No floor: the down button stops at the pose, this keeps pulling (capped to
        // MAX_LOWER_MV in drive()) until another command or a take
        pto_.request(Pto::Mode::LIFT);
        height_target_deg_ = matchload_height_deg_;
        drive(-MAX_VOLTAGE);
        try_take_from_loader();
        break;

    case State::IDLE:
        hold();
        // Resting in the matchload pose keeps the loader sensor armed, so the piece
        // after a scored matchload is taken without another B press. IDLE rather than a
        // waiting state: that would hold the PTO every tick and leave the intake dead
        // for as long as the lift sat at the loader.
        try_take_from_loader();
        break;
    }

    apply_end_effector();
    log_debug_state();
}

void Lift::set_drive_speed(double in_per_s)
{
    drive_speed_in_s_ = std::fabs(in_per_s);
    drive_speed_ms_ = pros::millis();
}

void Lift::try_take_from_loader()
{
    // Not while a grab holds the claw closed; otherwise the claw has to be where the
    // matchload setting wants it (open, or closed with set_matchload_claw_closed)
    const ClampPos waiting_clamp = matchload_claw_closed_ ? ClampPos::CLOSED : ClampPos::OPEN;
    if (mode_ != Mode::MATCHLOAD || grab_held_ || clamp_target_ != waiting_clamp)
        return;
    // A clear reading while the claw is still opening counts: the piece usually
    // arrives during CLAW_OPEN_MS, and only the clear -> blocked change has to be
    // seen (boot 10232026-66: 232..134 mm on the approach all fell inside the open,
    // then the piece sat at 37-105 mm ignored until the node's raise_to closed the claw)
    const int clear_d = get_loader_distance_mm();
    if (!loader_seen_clear_ && clear_d >= LOADER_DISTANCE_MM && clear_d != PROS_ERR)
    {
        loader_seen_clear_ = true;
        Logger::getInstance()->log("Lift matchload: loader clear (%d mm) -> armed", clear_d);
    }
    // The take itself waits until the jaws are fully open: not mid-open (straight
    // after boot, a preload in view would otherwise be taken before the route's
    // first grab)
    if (!clamp_done())
    {
        loader_in_range_ticks_ = 0;
        return;
    }
    // Off the pose the jaw sweeps through the beam and reads like a piece
    if (std::fabs(get_position() - matchload_height_deg_) > LOADER_ARM_TOLERANCE_DEG)
    {
        loader_in_range_ticks_ = 0;
        if (!off_pose_take_logged_)
            Logger::getInstance()->log("Lift matchload: winch at %.1f deg, more than %.1f deg off the pose -> loader not armed",
                                       get_position(), LOADER_ARM_TOLERANCE_DEG);
        off_pose_take_logged_ = true;
        return;
    }
    // 9999 (nothing in view) and anything past the threshold count as clear (recorded
    // above); an error reading does not
    if (!loader_in_range())
    {
        loader_in_range_ticks_ = 0;
        return;
    }
    // A jaw left in the beam by a short open reads like a piece, but never reads clear
    if (!loader_seen_clear_)
    {
        if (!unclear_take_logged_)
            Logger::getInstance()->log("Lift matchload: loader reads %d mm but has not read clear since the claw opened or the last return/matchload -> ignored",
                                       get_loader_distance_mm());
        unclear_take_logged_ = true;
        return;
    }
    // When to close depends on how fast the piece is coming in. Driving into it, the
    // claw starts closing LOADER_LEAD_MS before the piece reaches LOADER_SEAT_MM, so the
    // jaws shut as it seats: a fixed 150 mm fired 185 ms early at 18 in/s and the jaws
    // pushed the piece back out (boot 10232026-70, 130 -> 199 mm), while 116 mm at
    // 26 in/s (110 ms) seated it. Stopped, only a seated piece is taken: the jaw itself
    // reads 88-100 mm when an open leaves it at the edge of the beam, flickering clear
    // and then holding still (boot 10232026-78, driver matchloads at 24.2 and 27.1 s),
    // and a real piece seats at 27-60 mm.
    const int d = get_loader_distance_mm();
    const uint32_t now = pros::millis();
    const bool new_run = ++loader_in_range_ticks_ == 1;
    // The sensor updates about every 33 ms, so consecutive ticks mostly re-read one
    // sample: count a new one when the value changes, or when it has held long enough
    // that the sensor must have re-sampled the same distance (a piece sitting still).
    // One sample is not enough to take on: boot 10232026-74 closed on a lone 85 mm
    // between 208 and 254 mm with nothing entering the claw.
    if (new_run || d != loader_sample_mm_ || now - loader_sample_ms_ >= LOADER_SAMPLE_MS)
    {
        loader_sample_mm_ = d;
        loader_sample_ms_ = now;
        loader_in_range_samples_ = new_run ? 1 : loader_in_range_samples_ + 1;
    }
    // A speed older than a couple of ticks is from a trajectory that has ended
    const double speed_in_s = now - drive_speed_ms_ <= DRIVE_SPEED_STALE_MS ? drive_speed_in_s_ : 0.0;
    const double speed_mm_s = speed_in_s * 25.4;
    const double arrive_ms = speed_mm_s > 0.0 ? 1000.0 * std::max(d - LOADER_SEAT_MM, 0) / speed_mm_s : -1.0;
    const bool confirmed = loader_in_range_ticks_ >= LOADER_CONFIRM_TICKS &&
                           loader_in_range_samples_ >= LOADER_CONFIRM_SAMPLES;
    const bool seated = d <= LOADER_SEATED_MM && confirmed;
    // The last LOADER_APPROACH_SAMPLES samples each clearly closer than the one before
    // (tracked out to LOADER_TRACK_MM, so the drop into range counts): a piece on the
    // field coming in drops 15-35 mm a sample from ~260 mm, while a jaw riding on the
    // robot holds still or wobbles (boot 10232026-98: 99 -> 110 -> 126 -> 108 mm took on
    // the one dip) and a piece pushed ahead of the claw creeps (10232026-74: 126 -> 119)
    bool closing_in = loader_track_count_ >= LOADER_APPROACH_SAMPLES;
    for (int i = 1; closing_in && i < LOADER_APPROACH_SAMPLES; ++i)
        closing_in = loader_track_mm_[i - 1] - loader_track_mm_[i] >= LOADER_APPROACH_DROP_MM;
    const bool arriving = speed_in_s >= LOADER_MIN_APPROACH_IN_S && arrive_ms <= LOADER_LEAD_MS &&
                          closing_in && confirmed;
    if (!seated && !arriving)
        return;
    char why[48];
    if (seated)
        std::snprintf(why, sizeof(why), "seated");
    else
        std::snprintf(why, sizeof(why), "arriving in %.0f ms at %.1f in/s", arrive_ms, speed_in_s);
    // PRIMED closes the claw
    mode_ = Mode::PRIMED;
    if (matchload_claw_closed_)
    {
        // Already closed: nothing to wait for
        fast_take_ = false;
        state_ = State::MATCHLOAD_RAISE;
        move_start_ms_ = now;
        Logger::getInstance()->log("Lift matchload: loader seen (%d mm, %s) with claw closed -> raising to %.1f deg",
                                   d, why, matchload_prime_height_deg_);
        return;
    }
    if (fast_take_)
    {
        // One take only: the auto re-arm after the next score closes first again
        fast_take_ = false;
        state_ = State::MATCHLOAD_RAISE;
        move_start_ms_ = now;
        Logger::getInstance()->log("Lift matchload: loader seen (%d mm, %s) -> closing claw and raising to %.1f deg",
                                   d, why, matchload_prime_height_deg_);
        return;
    }
    state_ = State::MATCHLOAD_CLAMP;
    Logger::getInstance()->log("Lift matchload: loader seen (%d mm, %s) -> closing claw", d, why);
}

void Lift::set_clamp(ClampPos pos)
{
    if (pos == clamp_target_)
        return;
    clamp_target_ = pos;
    restart_claw_move();
    reopened_ = false;
    disarm_loader();
    Logger::getInstance()->log("Lift clamp -> %s (%s)", clamp_name(pos), mode_name(mode_));
}

void Lift::reopen_claw(const char *why)
{
    // Once per open: a second re-open (return_home then matchload, back to back) would
    // only push the arming back another CLAW_OPEN_MS. A CLOSED target opens fresh anyway.
    if (clamp_target_ != ClampPos::OPEN || reopened_)
        return;
    reopened_ = true;
    restart_claw_move();
    disarm_loader();
    Logger::getInstance()->log("Lift clamp -> OPEN again (%s, claw %.1f deg)", why, get_claw_position());
}

void Lift::disarm_loader()
{
    loader_seen_clear_ = false;
    unclear_take_logged_ = false;
    off_pose_take_logged_ = false;
    loader_in_range_ticks_ = 0;
}

void Lift::disarm_loader_unless_clear(const char *why)
{
    // Clear right now is a fresh clear reading, so the arm is not stale: a piece that
    // arrives during the move is still a clear -> blocked change (boot 10212026-41: the
    // route's matchload at 9.71 s disarmed with the loader at 199 mm, the piece slid in
    // during the move and sat at 37-65 mm ignored until a timed raise closed the claw)
    const int d = get_loader_distance_mm();
    if (loader_seen_clear_ && d >= LOADER_DISTANCE_MM && d != PROS_ERR)
    {
        unclear_take_logged_ = false;
        off_pose_take_logged_ = false;
        loader_in_range_ticks_ = 0;
        Logger::getInstance()->log("Lift matchload: %s with loader clear (%d mm) -> stays armed", why, d);
        return;
    }
    disarm_loader();
}

Lift::ClampPos Lift::mode_clamp() const
{
    switch (mode_)
    {
    case Mode::PRIMED:    return primed_claw_open_ ? ClampPos::OPEN : ClampPos::CLOSED;
    case Mode::MATCHLOAD:
        return grab_held_ || matchload_claw_closed_ ? ClampPos::CLOSED : ClampPos::OPEN;
    case Mode::SCORING:
    default:              return ClampPos::OPEN;
    }
}

void Lift::apply_end_effector()
{
    // A grab only means anything in the rest pose, and so does a pending fast take
    if (grab_held_ && mode_ != Mode::MATCHLOAD)
        grab_held_ = false;
    if (fast_take_ && mode_ != Mode::MATCHLOAD)
        fast_take_ = false;
    if (primed_claw_open_ && mode_ != Mode::PRIMED)
        primed_claw_open_ = false;

    if (!boot_hold_)
        set_clamp(mode_clamp());
    boot_hold_ = false;

    // No position control: open spins for CLAW_OPEN_MS and then brakes where it got to;
    // closed runs in hard for CLAW_CLOSE_MS and then keeps a light squeeze on the piece
    int claw_mv = 0;
    if (clamp_target_ == ClampPos::OPEN)
        claw_mv = clamp_done() ? 0 : CLAW_OPEN_MV;
    else
        claw_mv = -(clamp_done() ? CLAW_SQUEEZE_MV : CLAW_CLOSE_MV);

    if (claw_mv == 0)
        claw_motor_.brake();
    else
        claw_motor_.move_voltage(CLAW_DIRECTION * claw_mv);
    last_claw_mv_ = claw_mv;
}
