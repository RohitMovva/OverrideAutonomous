#include "hardware/claw.hpp"
#include "utilities/logger.hpp"
#include "pros/rtos.hpp"

const char *Claw::state_name(State s)
{
    switch (s)
    {
    case State::IDLE:    return "IDLE";
    case State::DESCEND: return "DESCEND";
    case State::RELEASE: return "RELEASE";
    case State::LOWER:   return "LOWER";
    }
    return "?";
}

Claw::Claw(pros::MotorGroup &rollers, EnhancedDigitalOut &piston, pros::Distance &clamp_sensor,
           pros::Distance &tower_sensor, Lift &lift)
    : rollers_(rollers), piston_(piston), clamp_sensor_(clamp_sensor),
      tower_sensor_(tower_sensor), lift_(lift)
{
}

void Claw::initialize()
{
    state_ = State::IDLE;
    closed_ = true;
    piston_.set_state(CLOSED_STATE);
    Logger::getInstance()->log("Claw initialized CLOSED");
}

int Claw::clamp_mm() const
{
    return clamp_sensor_.get_distance();
}

int Claw::tower_mm() const
{
    return tower_sensor_.get_distance();
}

void Claw::set_piston(bool closed, const char *why)
{
    piston_.set_state(closed ? CLOSED_STATE : !CLOSED_STATE);
    if (closed != closed_)
    {
        Logger::getInstance()->log("Claw %s (%s) lift=%.1f clamp=%d mm", closed ? "CLOSED" : "OPEN",
                                   why, lift_.get_position(), clamp_mm());
    }
    if (!closed && closed_)
    {
        // A fresh open: the jaws have to read empty before the auto-clamp may fire
        seen_clear_ = false;
        clamp_ticks_ = 0;
    }
    closed_ = closed;
}

void Claw::enter(State s, const char *why)
{
    state_ = s;
    state_start_ms_ = pros::millis();
    tower_seen_ticks_ = 0;
    tower_clear_ticks_ = 0;
    Logger::getInstance()->log("Claw score %s (%s) lift=%.1f tower=%d mm", state_name(s), why,
                               lift_.get_position(), tower_mm());
}

void Claw::open()
{
    set_piston(false, "open");
}

void Claw::close()
{
    set_piston(true, "close");
}

void Claw::toggle()
{
    if (in_score())
        cancel();
    set_piston(!closed_, "toggle");
}

void Claw::score()
{
    if (!closed_)
    {
        Logger::getInstance()->log("Claw score ignored: claw is open");
        return;
    }
    score_at_deg_ = -1.0;
    enter(State::DESCEND, "score");
}

void Claw::score_at(double lift_deg)
{
    if (!closed_)
    {
        Logger::getInstance()->log("Claw score_at ignored: claw is open");
        return;
    }
    score_at_deg_ = lift_deg;
    lift_.move_to(lift_deg);
    enter(State::DESCEND, "score_at");
}

void Claw::cancel()
{
    if (!in_score())
        return;
    lift_.stop();
    enter(State::IDLE, "cancelled");
}

void Claw::ready_for_piece()
{
    if (in_score())
        cancel();
    set_piston(false, "ready for piece");
    lift_.return_home();
}

void Claw::update_auto_clamp(int clamp)
{
    // 9999 = nothing in view; <= 0 = sensor error. Errors neither arm nor count.
    if (clamp <= 0)
        return;
    if (clamp > CLAMP_CLEAR_MM)
        seen_clear_ = true;
    if (closed_ || !seen_clear_ || !lift_.is_home() || state_ != State::IDLE)
    {
        clamp_ticks_ = 0;
        return;
    }
    clamp_ticks_ = clamp < CLAMP_MM ? clamp_ticks_ + 1 : 0;
    if (clamp_ticks_ >= CLAMP_CONFIRM_TICKS)
    {
        set_piston(true, "auto-clamp");
        clamp_ticks_ = 0;
    }
}

void Claw::update()
{
    const uint32_t now = pros::millis();
    const int clamp = clamp_mm();
    const int tower = tower_mm();
    const bool tower_valid = tower > 0;
    if (tower_valid)
    {
        tower_seen_ticks_ = tower < TOWER_MM ? tower_seen_ticks_ + 1 : 0;
        tower_clear_ticks_ = tower >= TOWER_MM ? tower_clear_ticks_ + 1 : 0;
    }

    int roller = IDLE_MV;
    switch (state_)
    {
    case State::IDLE:
        break;

    case State::DESCEND:
    {
        const bool by_angle = score_at_deg_ >= 0.0;
        if (by_angle ? lift_.is_settled() : tower_seen_ticks_ >= TOWER_CONFIRM_TICKS)
        {
            lift_.stop();
            set_piston(false, by_angle ? "score_at height" : "tower seen");
            enter(State::RELEASE, by_angle ? "at height" : "tower seen");
            roller = REVERSE_MV;
        }
        // The lift is MANUAL while driven down, so the bottom is judged by its angle
        else if (now - state_start_ms_ >= SCORE_DESCEND_TIMEOUT_MS ||
                 lift_.get_position() <= Lift::MIN_ANGLE_DEG + Lift::HOME_TOLERANCE_DEG)
        {
            Logger::getInstance()->logError("Claw score: no tower after %u ms (lift %.1f deg); releasing here",
                                            static_cast<unsigned>(now - state_start_ms_), lift_.get_position());
            lift_.stop();
            set_piston(false, "descend timed out");
            enter(State::RELEASE, "timeout");
            roller = REVERSE_MV;
        }
        else if (!by_angle)
        {
            lift_.drive(SCORE_DESCEND_MV);
        }
        break;
    }

    case State::RELEASE:
        roller = REVERSE_MV;
        if (tower_clear_ticks_ >= TOWER_CONFIRM_TICKS ||
            (auton_ && now - state_start_ms_ >= SCORE_RELEASE_TIMEOUT_MS))
        {
            const bool cleared = tower_clear_ticks_ >= TOWER_CONFIRM_TICKS;
            if (!cleared)
                Logger::getInstance()->logWarning("Claw score: tower still seen after %u ms; lowering anyway",
                                                  static_cast<unsigned>(SCORE_RELEASE_TIMEOUT_MS));
            lift_.return_home();
            enter(State::LOWER, cleared ? "tower clear" : "release timeout");
            roller = IDLE_MV;
        }
        break;

    case State::LOWER:
        if (lift_.is_home())
            enter(State::IDLE, "at bottom");
        else if (lift_.is_settled())
            enter(State::IDLE, "lift stopped short of the bottom");
        break;
    }

    update_auto_clamp(clamp);

    roller_mv_ = roller;
    rollers_.move_voltage(roller_mv_);

    if (in_score() || now - last_log_ms_ >= LOG_PERIOD_MS)
    {
        last_log_ms_ = now;
        log_state(clamp, tower);
    }
}

// CLAWCTL state=<name> closed=<0/1> clamp=<mm> tower=<mm> roller=<mV> armed=<0/1> lift=<deg>
// armed = the clamp sensor has read clear since the claw last opened.
void Claw::log_state(int clamp, int tower)
{
    Logger::getInstance()->log("CLAWCTL state=%s closed=%d clamp=%d tower=%d roller=%d armed=%d lift=%.1f",
                               state_name(state_), closed_ ? 1 : 0, clamp, tower, roller_mv_,
                               seen_clear_ ? 1 : 0, lift_.get_position());
}
