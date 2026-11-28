#include "hardware/chainbar.hpp"
#include "utilities/logger.hpp"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cmath>

namespace
{
    constexpr double DEG_TO_RAD = M_PI / 180.0;
}

Chainbar::Chainbar(pros::Motor &motor, EnhancedDigitalOut &claw)
    : motor_(motor), claw_(claw),
      pid_(KP, KI, KD, -MAX_MV, MAX_MV, INTEGRAL_LIMIT, 1.0, KI_BAND_DEG)
{
    for (std::size_t i = 0; i < angles_.size(); ++i)
        angles_[i] = pose_angle(static_cast<Pose>(i));
}

void Chainbar::initialize()
{
    motor_.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    motor_.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    motor_.tare_position();
    pose_ = Pose::BOOT;
    state_ = State::HOLDING;
    target_deg_ = 0.0;
    set_claw(false);
    pid_.reset();
    Logger::getInstance()->log("Chainbar initialized at BOOT (encoder zeroed, claw CLOSED)");
}

double Chainbar::pose_angle(Pose pose)
{
    switch (pose)
    {
    case Pose::STACK:          return STACK_DEG;
    case Pose::PIN:            return PIN_DEG;
    case Pose::ALLIANCE_EMPTY: return ALLIANCE_EMPTY_DEG;
    case Pose::ALLIANCE_PIN:   return ALLIANCE_PIN_DEG;
    case Pose::NEUTRAL_PIN:    return NEUTRAL_PIN_DEG;
    case Pose::DORMANT:        return DORMANT_DEG;
    default:                   return 0.0;
    }
}

bool Chainbar::pose_claw_open(Pose pose)
{
    return pose == Pose::STACK || pose == Pose::PIN || pose == Pose::DORMANT;
}

const char *Chainbar::pose_name(Pose pose)
{
    switch (pose)
    {
    case Pose::STACK:          return "STACK";
    case Pose::PIN:            return "PIN";
    case Pose::ALLIANCE_EMPTY: return "ALLIANCE_EMPTY";
    case Pose::ALLIANCE_PIN:   return "ALLIANCE_PIN";
    case Pose::NEUTRAL_PIN:    return "NEUTRAL_PIN";
    case Pose::DORMANT:        return "DORMANT";
    default:                   return "BOOT";
    }
}

const char *Chainbar::state_name(State state)
{
    switch (state)
    {
    case State::CLAMPING: return "CLAMPING";
    case State::MOVING:   return "MOVING";
    default:              return "HOLDING";
    }
}

double Chainbar::get_angle() const
{
    return BAR_DIRECTION * motor_.get_position() / GEAR_RATIO;
}

double Chainbar::get_velocity_dps() const
{
    // rpm at the motor output -> bar deg/s
    return BAR_DIRECTION * motor_.get_actual_velocity() * 6.0 / GEAR_RATIO;
}

void Chainbar::set_claw(bool open)
{
    claw_.set_state(open ? CLAW_OPEN_STATE : !CLAW_OPEN_STATE);
    claw_open_ = open;
}

void Chainbar::command(Pose pose)
{
    if (pose == pose_)
        return;
    const double from = get_angle();
    pose_ = pose;
    const bool open = pose_claw_open(pose);
    Logger::getInstance()->log("Chainbar -> %s (%.1f deg, claw %s) from %.1f deg",
                               pose_name(pose), angle_for(pose), open ? "OPEN" : "CLOSED", from);
    if (!open && claw_open_)
    {
        // Prime: grip before swinging. Hold the bar where it is while the claw closes.
        set_claw(false);
        target_deg_ = from;
        pid_.reset();
        clamp_start_ms_ = pros::millis();
        state_ = State::CLAMPING;
        return;
    }
    set_claw(open);
    start_move();
}

void Chainbar::set_pose_angle(Pose pose, double deg)
{
    if (pose == Pose::BOOT)
        return;
    const double clamped = std::clamp(deg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    angles_[static_cast<std::size_t>(pose)] = clamped;
    Logger::getInstance()->log("CHAINTUNE %s_DEG=%.1f", pose_name(pose), clamped);
    // While CLAMPING the move has not started; start_move() will pick the new angle up
    if (pose == pose_ && state_ != State::CLAMPING)
        start_move();
}

void Chainbar::toggle_claw()
{
    set_claw(!claw_open_);
    Logger::getInstance()->log("Chainbar claw %s by hand at %s", claw_open_ ? "OPEN" : "CLOSED",
                               pose_name(pose_));
}

void Chainbar::start_move()
{
    target_deg_ = std::clamp(angle_for(pose_), MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    pid_.reset();
    move_start_ms_ = pros::millis();
    state_ = State::MOVING;
}

void Chainbar::drive_to_target()
{
    const double angle = get_angle();
    const double gravity = KG_MV * std::cos((angle - HORIZONTAL_DEG) * DEG_TO_RAD);
    const double out = pid_.calculate(target_deg_, angle, get_velocity_dps(), gravity);
    last_mv_ = static_cast<int>(std::lround(out));
    motor_.move_voltage(BAR_DIRECTION * last_mv_);
}

void Chainbar::log_debug_state() const
{
    const double angle = get_angle();
    Logger::getInstance()->log(
        "CHAINDBG pose=%s state=%s claw=%s | BAR tgt=%.1f act=%.1f err=%.1f dps=%.1f mv=%d",
        pose_name(pose_), state_name(state_), claw_open_ ? "OPEN" : "CLOSED",
        target_deg_, angle, target_deg_ - angle, get_velocity_dps(), last_mv_);
}

void Chainbar::update()
{
    const uint32_t now = pros::millis();
    if (state_ == State::CLAMPING && now - clamp_start_ms_ >= CLAW_CLOSE_MS)
    {
        start_move();
    }

    drive_to_target();

    if (state_ == State::HOLDING)
        return;

    if (state_ == State::MOVING)
    {
        const double err = target_deg_ - get_angle();
        if (std::fabs(err) <= ANGLE_TOLERANCE_DEG && std::fabs(get_velocity_dps()) <= SETTLE_DPS)
        {
            state_ = State::HOLDING;
            log_debug_state();
            Logger::getInstance()->log("Chainbar settled at %s after %u ms (err %.1f deg)",
                                       pose_name(pose_), now - move_start_ms_, err);
            return;
        }
        if (now - move_start_ms_ >= MOVE_TIMEOUT_MS)
        {
            state_ = State::HOLDING;
            // Logged before the retarget so the line shows how far short it stopped
            log_debug_state();
            Logger::getInstance()->logError("Chainbar move to %s TIMED OUT after %u ms (at %.1f, target %.1f)",
                                            pose_name(pose_), now - move_start_ms_, get_angle(), target_deg_);
            target_deg_ = get_angle();
            pid_.reset();
            return;
        }
    }
    log_debug_state();
}
