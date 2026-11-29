#include "hardware/lift.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include "config.hpp" // after <cmath>: units.hpp uses M_PI without including it
#include "utilities/logger.hpp"
#include "pros/rtos.hpp"

const char *Lift::state_name(State s)
{
    switch (s)
    {
    case State::HOME:     return "HOME";
    case State::HOLD:     return "HOLD";
    case State::MANUAL:   return "MANUAL";
    case State::STOPPING: return "STOPPING";
    case State::MOVE:     return "MOVE";
    case State::SWEEP:    return "SWEEP";
    }
    return "?";
}

Lift::Lift(Differential &differential, pros::Rotation &rotation)
    : diff_(differential), rotation_(rotation)
{
}

void Lift::initialize()
{
    rotation_.set_data_rate(5);
    rotation_.reset_position();
    // The motors (coast, degrees, zeroed) are Differential::initialize's
    state_ = State::HOME;
    state_start_ms_ = pros::millis();
    hold_target_deg_ = 0.0;
    applied_mv_ = 0;
    vel_est_ = 0.0;
    vel_prev_ms_ = 0; // the first update() only takes the baseline
    Logger::getInstance()->log("Lift initialized (bottom = %.1f deg, max %.1f deg)",
                               get_position(), MAX_ANGLE_DEG);
}

double Lift::get_position() const
{
    return rotation_.get_position() / 100.0;
}


double Lift::target() const
{
    return state_ == State::MOVE ? move_target_deg_ : hold_target_deg_;
}

void Lift::move_up()
{
    manual_mv_ = MANUAL_MV;
}

void Lift::move_down()
{
    manual_mv_ = -MANUAL_MV;
}

void Lift::drive(int millivolts)
{
    manual_mv_ = std::clamp(millivolts, -MANUAL_MV, MANUAL_MV);
}

void Lift::move_to(double angle_deg)
{
    move_target_deg_ = std::clamp(angle_deg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    state_ = State::MOVE;
    state_start_ms_ = pros::millis();
    in_tolerance_since_ms_ = 0;
    integral_mv_ = 0.0;
    Logger::getInstance()->log("Lift move to %.1f deg from %.1f deg", move_target_deg_, get_position());
}

void Lift::return_home()
{
    move_to(MIN_ANGLE_DEG);
}

void Lift::stop()
{
    if (state_ == State::HOME || state_ == State::HOLD)
        return;
    state_ = State::STOPPING;
    state_start_ms_ = pros::millis();
    Logger::getInstance()->log("Lift stop at %.1f deg", get_position());
}

void Lift::sweep()
{
    state_ = State::SWEEP;
    state_start_ms_ = pros::millis();
    sweep_dir_ = get_position() < MAX_ANGLE_DEG - SWEEP_MARGIN_DEG ? 1 : -1;
    sweep_cycle_ = 0;
    sweep_pause_until_ = 0;
    Logger::getInstance()->log("Lift sweep: %d cycles at %d rpm between %.1f and %.1f deg, from %.1f deg",
                               SWEEP_CYCLES, SWEEP_RPM, MIN_ANGLE_DEG + SWEEP_MARGIN_DEG,
                               MAX_ANGLE_DEG - SWEEP_MARGIN_DEG, get_position());
}

void Lift::enter_hold(double angle_deg, const char *why)
{
    hold_target_deg_ = std::clamp(angle_deg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    integral_mv_ = 0.0;
    // Within the tolerance either side: a reading well below the bottom is a fault (a
    // reversed sensor, or a power-on with the lift up), not a reason to cut the power
    if (hold_target_deg_ <= MIN_ANGLE_DEG + HOME_TOLERANCE_DEG &&
        std::fabs(get_position() - MIN_ANGLE_DEG) <= HOME_TOLERANCE_DEG)
    {
        state_ = State::HOME;
        hold_target_deg_ = MIN_ANGLE_DEG;
    }
    else
    {
        state_ = State::HOLD;
    }
    state_start_ms_ = pros::millis();
    Logger::getInstance()->log("Lift %s at %.1f deg (%s)", state_name(state_), hold_target_deg_, why);
}

int Lift::manual_mv(int requested_mv, double pos) const
{
    const int dir = requested_mv > 0 ? 1 : -1;
    const double room = dir > 0 ? MAX_ANGLE_DEG - pos : pos - MIN_ANGLE_DEG;
    if (room <= 0.0)
        return 0;
    const double scale = std::min(1.0, room / SOFT_LIMIT_ZONE_DEG);
    const int magnitude = std::abs(requested_mv);
    const int mv = std::max(std::min(SOFT_LIMIT_MIN_MV, magnitude), static_cast<int>(magnitude * scale));
    return dir * mv;
}

int Lift::pid(double target_deg, double pos, double vel, int max_mv)
{
    const double error = target_deg - pos;
    const double dt_s = Config::DT / 1000.0;
    integral_mv_ = std::clamp(integral_mv_ + KI * error * dt_s,
                              static_cast<double>(-INTEGRAL_LIMIT_MV),
                              static_cast<double>(INTEGRAL_LIMIT_MV));
    // Derivative on the measured speed, not the error, so a new target does not kick
    const double out = KP * error - KD * vel + integral_mv_;
    return static_cast<int>(std::clamp(out, static_cast<double>(-max_mv), static_cast<double>(max_mv)));
}

void Lift::apply(int desired_mv)
{
    if (direct_last_tick_)
    {
        // Out of the sweep's velocity control: slew from what the motor really has
        applied_mv_ = diff_.lift_measured_mv();
        direct_last_tick_ = false;
    }
    int next = desired_mv;
    const int prev = applied_mv_;
    const bool same_sign = (prev >= 0 && desired_mv >= 0) || (prev <= 0 && desired_mv <= 0);
    if (same_sign && std::abs(desired_mv) > std::abs(prev))
    {
        // Growing: accelerate no faster than ACCEL_MV_PER_TICK
        const int step = std::min(std::abs(desired_mv) - std::abs(prev), ACCEL_MV_PER_TICK);
        next = prev + (desired_mv >= 0 ? step : -step);
    }
    else if (desired_mv != prev)
    {
        // Shrinking or reversing: come down toward zero no faster than DECEL_MV_PER_TICK,
        // and only start the other way once zero has been reached
        const int target = same_sign ? desired_mv : 0;
        const int step = std::min(std::abs(prev - target), DECEL_MV_PER_TICK);
        next = prev + (target > prev ? step : -step);
    }
    applied_mv_ = next;
    diff_.lift_voltage(applied_mv_);
}

void Lift::update()
{
    const uint32_t now = pros::millis();
    const double pos = get_position();
    if (vel_prev_ms_ != 0 && now > vel_prev_ms_)
    {
        const double raw = (pos - vel_prev_pos_) / ((now - vel_prev_ms_) / 1000.0);
        vel_est_ += VEL_FILTER_ALPHA * (raw - vel_est_);
    }
    vel_prev_pos_ = pos;
    vel_prev_ms_ = now;
    const double vel = vel_est_;
    const int requested = manual_mv_;
    manual_mv_ = 0;
    const int dir = requested > 0 ? 1 : requested < 0 ? -1 : 0;

    // A button held this tick takes over from anything else
    if (dir != 0)
    {
        if (state_ != State::MANUAL || dir != last_manual_dir_)
            Logger::getInstance()->log("Lift manual %s from %.1f deg", dir > 0 ? "UP" : "DOWN", pos);
        state_ = State::MANUAL;
        last_manual_dir_ = dir;
        state_start_ms_ = now;
    }
    else if (state_ == State::MANUAL)
    {
        state_ = State::STOPPING;
        state_start_ms_ = now;
    }

    int desired = 0;
    switch (state_)
    {
    case State::MANUAL:
        desired = manual_mv(requested, pos);
        if (desired == 0)
        {
            // Pressed against a limit: hold there rather than going slack
            desired = pid(dir > 0 ? MAX_ANGLE_DEG : MIN_ANGLE_DEG, pos, vel, HOLD_MAX_MV);
        }
        break;

    case State::STOPPING:
        desired = 0;
        if (applied_mv_ == 0 &&
            (std::fabs(vel) < HOLD_CAPTURE_DEG_S || now - state_start_ms_ >= STOP_TIMEOUT_MS))
        {
            enter_hold(pos, "released");
            desired = 0;
        }
        break;

    case State::MOVE:
    {
        desired = pid(move_target_deg_, pos, vel, MOVE_MAX_MV);
        if (std::fabs(move_target_deg_ - pos) <= TOLERANCE_DEG)
        {
            if (in_tolerance_since_ms_ == 0)
                in_tolerance_since_ms_ = now;
            else if (now - in_tolerance_since_ms_ >= SETTLE_MS)
                enter_hold(move_target_deg_, "move done");
        }
        else
        {
            in_tolerance_since_ms_ = 0;
        }
        if (state_ == State::MOVE && now - state_start_ms_ >= MOVE_TIMEOUT_MS)
        {
            Logger::getInstance()->logError("Lift move to %.1f deg TIMED OUT at %.1f deg",
                                            move_target_deg_, pos);
            enter_hold(pos, "move timed out");
        }
        break;
    }

    case State::HOLD:
        desired = pid(hold_target_deg_, pos, vel, HOLD_MAX_MV);
        break;

    case State::HOME:
        desired = 0;
        if (pos > MIN_ANGLE_DEG + HOME_DRIFT_DEG)
        {
            // Released, the bands (or a bump) have lifted it: take the motors back
            Logger::getInstance()->log("Lift drifted to %.1f deg off the bottom; returning", pos);
            return_home();
            desired = pid(move_target_deg_, pos, vel, MOVE_MAX_MV);
        }
        break;

    case State::SWEEP:
    {
        if (now - state_start_ms_ >= SWEEP_TIMEOUT_MS)
        {
            Logger::getInstance()->logError("Lift sweep TIMED OUT at %.1f deg", pos);
            direct_last_tick_ = true;
            enter_hold(pos, "sweep timed out");
            desired = pid(hold_target_deg_, pos, vel, HOLD_MAX_MV);
            break;
        }
        int rpm = 0;
        // Stalled: no progress while commanded to move
        const bool slow = now >= sweep_pause_until_ && std::fabs(diff_.lift_rpm()) < SWEEP_STALL_RPM;
        if (!slow || state_start_ms_ + SWEEP_PAUSE_MS > now)
            sweep_stall_since_ = 0;
        else if (sweep_stall_since_ == 0)
            sweep_stall_since_ = now;
        const bool stalled = sweep_stall_since_ != 0 && now - sweep_stall_since_ >= SWEEP_STALL_MS;
        if (stalled && sweep_dir_ < 0)
        {
            Logger::getInstance()->logWarning("Lift sweep stalled falling at %.1f deg; ending it", pos);
            direct_last_tick_ = true;
            enter_hold(pos, "sweep stalled");
            desired = pid(hold_target_deg_, pos, vel, HOLD_MAX_MV);
            break;
        }
        if (now >= sweep_pause_until_)
        {
            if (stalled && sweep_dir_ > 0)
            {
                Logger::getInstance()->logWarning("Lift sweep stalled rising at %.1f deg; turning back", pos);
                sweep_dir_ = -1;
                sweep_pause_until_ = now + SWEEP_PAUSE_MS;
                sweep_stall_since_ = 0;
            }
            else if (sweep_dir_ > 0 && pos >= MAX_ANGLE_DEG - SWEEP_MARGIN_DEG)
            {
                sweep_dir_ = -1;
                sweep_pause_until_ = now + SWEEP_PAUSE_MS;
            }
            else if (sweep_dir_ < 0 && pos <= MIN_ANGLE_DEG + SWEEP_MARGIN_DEG)
            {
                if (++sweep_cycle_ >= SWEEP_CYCLES)
                {
                    Logger::getInstance()->log("Lift sweep done at %.1f deg", pos);
                    direct_last_tick_ = true;
                    enter_hold(pos, "sweep done");
                    desired = pid(hold_target_deg_, pos, vel, HOLD_MAX_MV);
                    break;
                }
                sweep_dir_ = 1;
                sweep_pause_until_ = now + SWEEP_PAUSE_MS;
            }
            else
            {
                rpm = sweep_dir_ * SWEEP_RPM;
            }
        }
        // The motors' own velocity loop: a steady speed, whatever the load
        diff_.lift_velocity(rpm);
        direct_last_tick_ = true;
        applied_mv_ = diff_.lift_measured_mv();
        desired = 0;
        break;
    }
    }

    if (state_ == State::HOME)
    {
        // Resting: the differential is the intake's until the lift needs it again
        applied_mv_ = 0;
        diff_.release_lift();
    }
    else if (state_ != State::SWEEP)
    {
        apply(desired);
    }

    const bool steady = state_ == State::HOME || state_ == State::HOLD;
    if (!steady || now - last_log_ms_ >= LOG_PERIOD_MS)
    {
        last_log_ms_ = now;
        log_state(pos, vel, desired);
    }
}

// LIFTCTL state=<name> pos=<deg> tgt=<deg> vel=<deg/s> want=<mV> mv=<mV> curMA=<mA> tempC=<C>
//         measMv=<mV> rpm=<rpm> torqNm=<Nm> motDeg=<deg>
// want = the controller's command, mv = what reached the motors after the slew limiter
// (in a SWEEP, their own voltage; 0 while resting with the motors released). The rest are
// the differential's lift side read as one motor (Differential): the mean applied
// voltage, speed and position of the two motors (the crank turns a quarter of speed and
// position), the SUM of their current and torque estimates, the hotter one's temperature.
// tools/lift_banding/from_logs.py turns torqNm (signed by measMv and rpm) into torque at
// the lift; tests/log_analysis/liftctl.py reads the line (tests/test_liftctl.py keeps the
// two in step). Before the differential (boots up to 0255) these were one motor's.
void Lift::log_state(double pos, double vel, int desired_mv)
{
    Logger::getInstance()->log("LIFTCTL state=%s pos=%.1f tgt=%.1f vel=%.1f want=%d mv=%d curMA=%d tempC=%.0f "
                               "measMv=%d rpm=%.1f torqNm=%.3f motDeg=%.1f",
                               state_name(state_), pos, target(), vel, desired_mv, applied_mv_,
                               diff_.current_ma(), diff_.temperature_c(),
                               diff_.lift_measured_mv(), diff_.lift_rpm(),
                               diff_.lift_torque_nm(), diff_.lift_position_deg());
}
