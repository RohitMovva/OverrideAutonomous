#include "hardware/roller_mech.hpp"
#include "utilities/logger.hpp"
#include "pros/rtos.hpp"
#include <cmath>
#include <cstdlib>

RollerMech::RollerMech(Pto &pto, pros::Optical &optical_a, pros::Optical &optical_b)
    : pto_(pto), sensors_{{&optical_a, 'A'}, {&optical_b, 'B'}}
{
    for (Sensor &s : sensors_)
    {
        s.optical->set_led_pwm(100);
        s.optical->set_integration_time(20.0);
    }
}

const char *RollerMech::color_name(Color c)
{
    switch (c)
    {
    case Color::RED:    return "RED";
    case Color::BLUE:   return "BLUE";
    case Color::YELLOW: return "YELLOW";
    default:            return "UNKNOWN";
    }
}

const char *RollerMech::state_name(State s)
{
    switch (s)
    {
    case State::SEEKING: return "SEEKING";
    case State::OVERRUN: return "OVERRUN";
    default:             return "IDLE";
    }
}

void RollerMech::set_target_color(Color color)
{
    if (color != Color::RED && color != Color::BLUE)
    {
        Logger::getInstance()->logError("RollerMech target must be RED or BLUE, got %s", color_name(color));
        return;
    }
    target_ = color;
    Logger::getInstance()->log("RollerMech target colour -> %s", color_name(target_));
}

void RollerMech::set_enabled(bool enabled)
{
    if (enabled == enabled_)
        return;
    enabled_ = enabled;
    Logger::getInstance()->log("RollerMech %s (target %s)", enabled_ ? "enabled" : "disabled",
                               color_name(target_));
}

bool RollerMech::needs_turning(int i) const
{
    if (!roller_in_view(i))
        return false;
    const Color seen = read_color(i);
    return seen != Color::UNKNOWN && seen != target_;
}

int RollerMech::sensor_needing_turn() const
{
    for (int i = 0; i < NUM_SENSORS; ++i)
        if (!sensors_[i].locked_out && needs_turning(i))
            return i;
    return -1;
}

bool RollerMech::roller_in_view(int i) const
{
    // A missing or wrong device returns PROS_ERR (INT32_MAX), which would read as a roller
    // right in front of the sensor (2026-11-10: optical B's port lent to a second IMU).
    const int32_t proximity = sensors_[i].optical->get_proximity();
    return proximity != PROS_ERR && proximity > PROXIMITY_THRESHOLD;
}

RollerMech::Color RollerMech::read_color(int i) const
{
    const double hue = sensors_[i].optical->get_hue();
    // A missing device returns PROS_ERR_F (infinity), which would pass the red wrap band.
    if (!std::isfinite(hue))
        return Color::UNKNOWN;
    if (hue < RED_HUE_MAX || hue > RED_HUE_MIN_WRAP)
        return Color::RED;
    if (hue >= YELLOW_HUE_MIN && hue <= YELLOW_HUE_MAX)
        return Color::YELLOW;
    if (hue >= BLUE_HUE_MIN && hue <= BLUE_HUE_MAX)
        return Color::BLUE;
    return Color::UNKNOWN;
}

int RollerMech::drive_mv() const
{
    const int magnitude = (state_ == State::OVERRUN) ? std::abs(OVERRUN_MV) : std::abs(SPIN_MV);
    return magnitude * spin_sign();
}

void RollerMech::stop_cycle(const char *why)
{
    if (state_ == State::IDLE)
        return;
    Logger::getInstance()->log("RollerMech stop (%s) opt=%c %lu ms into the cycle, state %s",
                               why, sensors_[active_].name,
                               static_cast<unsigned long>(pros::millis() - cycle_start_ms_),
                               state_name(state_));
    state_ = State::IDLE;
    active_ = -1;
    overrun_end_ms_ = 0;
    if (pto_.mode() == Pto::Mode::INTAKE)
        pto_.stop();
}

void RollerMech::abort_cycle(const char *why)
{
    if (state_ == State::IDLE)
        return;
    lock_out(active_);
    Logger::getInstance()->logError("RollerMech abort opt=%c: %s; locked out until the roller leaves view",
                                    sensors_[active_].name, why);
    stop_cycle(why);
}

void RollerMech::lock_out(int i)
{
    sensors_[i].locked_out = true;
    sensors_[i].locked_at_ms = pros::millis();
}

void RollerMech::update_lockouts()
{
    const uint32_t now = pros::millis();
    for (int i = 0; i < NUM_SENSORS; ++i)
    {
        Sensor &s = sensors_[i];
        if (!s.locked_out)
            continue;
        if (!roller_in_view(i))
        {
            s.locked_out = false;
            Logger::getInstance()->log("RollerMech opt=%c lockout cleared (out of view)", s.name);
        }
        else if (now - s.locked_at_ms >= LOCKOUT_MAX_MS)
        {
            // Still "in view": either the robot is parked on the roller or
            // PROXIMITY_THRESHOLD is too low for the sensor ever to read clear
            s.locked_out = false;
            Logger::getInstance()->log("RollerMech opt=%c lockout cleared after %lu ms (still in view, prox=%d)",
                                       s.name, static_cast<unsigned long>(now - s.locked_at_ms),
                                       static_cast<int>(s.optical->get_proximity()));
        }
    }
}

bool RollerMech::count_cycle_start(int i)
{
    Sensor &s = sensors_[i];
    const uint32_t now = pros::millis();
    if (s.window_cycles == 0 || now - s.window_start_ms > FIGHT_WINDOW_MS)
    {
        s.window_start_ms = now;
        s.window_cycles = 0;
    }
    if (++s.window_cycles < FIGHT_CYCLES)
        return true;
    lock_out(i);
    s.window_cycles = 0;
    Logger::getInstance()->logError("RollerMech opt=%c: %d cycles in %lu ms, roller keeps being turned back; "
                                    "locked out until the roller leaves view",
                                    s.name, FIGHT_CYCLES, static_cast<unsigned long>(now - s.window_start_ms));
    return false;
}

void RollerMech::update()
{
    update_cycle();
    log_debug_state();
    log_optical_state();
}

// Raw readings behind roller_in_view / read_color for both sensors, whatever the mech is
// doing, so PROXIMITY_THRESHOLD and the hue bands can be set from a log: compare prox
// with the roller up close against prox with nothing in front.
void RollerMech::log_optical_state()
{
    const uint32_t now = pros::millis();
    if (now - last_opt_log_ms_ < OPT_LOG_PERIOD_MS)
        return;
    last_opt_log_ms_ = now;
    const Sensor &a = sensors_[0];
    const Sensor &b = sensors_[1];
    Logger::getInstance()->log(
        "ROLLEROPT state=%s | A prox=%d hue=%.0f col=%s lock=%d | B prox=%d hue=%.0f col=%s lock=%d",
        state_name(state_),
        static_cast<int>(a.optical->get_proximity()), a.optical->get_hue(), color_name(read_color(0)),
        a.locked_out ? 1 : 0,
        static_cast<int>(b.optical->get_proximity()), b.optical->get_hue(), color_name(read_color(1)),
        b.locked_out ? 1 : 0);
}

// src=ROLLER while a cycle is driving the motors, INTAKE otherwise (the only other
// thing that runs them in INTAKE mode, and the roller is inhibited while it does). cmd
// is the last voltage sent to the PTO. rpm/mv/ma are what the three PTO motors measure
// (rpm at the cartridge output, already sign-corrected for the reversed ports), so a
// roller cycle and the intake can be compared on the same motors.
void RollerMech::log_debug_state()
{
    if (pto_.mode() != Pto::Mode::INTAKE)
        return;
    const int cmd = pto_.last_command_mv();
    if (cmd == 0 && state_ == State::IDLE)
        return;
    pros::MotorGroup &m = pto_.motors();
    const auto rpm = m.get_actual_velocity_all();
    const auto mv = m.get_voltage_all();
    const auto ma = m.get_current_draw_all();
    // A group call returns fewer entries if a motor is unplugged; log 0 for it
    const auto at = [](const auto &v, std::size_t i) { return i < v.size() ? v[i] : 0; };
    Logger::getInstance()->log(
        "ROLLERDBG src=%s state=%s cmd=%d "
        "| PTO rpm=%.0f,%.0f,%.0f mv=%d,%d,%d ma=%d,%d,%d",
        state_ == State::IDLE ? "INTAKE" : "ROLLER", state_name(state_), cmd,
        static_cast<double>(at(rpm, 0)), static_cast<double>(at(rpm, 1)),
        static_cast<double>(at(rpm, 2)),
        static_cast<int>(at(mv, 0)), static_cast<int>(at(mv, 1)), static_cast<int>(at(mv, 2)),
        static_cast<int>(at(ma, 0)), static_cast<int>(at(ma, 1)), static_cast<int>(at(ma, 2)));
}

void RollerMech::update_cycle()
{
    update_lockouts();
    if (!enabled_ || inhibited_)
    {
        stop_cycle(enabled_ ? "inhibited" : "disabled");
        return;
    }
    // Dormant unless the PTO is in intake mode. Only with shifts_pto_ does the mech put
    // it there itself, and only for a roller that needs turning, so an idle mech never
    // takes the motors off a lift that is holding height.
    if (!pto_.is_ready(Pto::Mode::INTAKE))
    {
        stop_cycle("PTO not in intake mode");
        if (shifts_pto_ && pto_.mode() != Pto::Mode::INTAKE)
        {
            const int i = sensor_needing_turn();
            if (i >= 0)
            {
                Logger::getInstance()->log("RollerMech shifting PTO to INTAKE: opt=%c sees %s, want %s",
                                           sensors_[i].name, color_name(read_color(i)), color_name(target_));
                pto_.request(Pto::Mode::INTAKE);
                prime_pending_ = false;
            }
            else if (prime_pending_)
            {
                Logger::getInstance()->log("RollerMech priming PTO to INTAKE ahead of the roller");
                pto_.request(Pto::Mode::INTAKE);
                prime_pending_ = false;
            }
        }
        return;
    }
    // Already in INTAKE: nothing left to prime
    prime_pending_ = false;

    const uint32_t now = pros::millis();
    switch (state_)
    {
    case State::OVERRUN:
    {
        // Colour no longer matters -- we are just running out the fixed time
        if (!roller_in_view(active_))
        {
            stop_cycle("roller left view");
            return;
        }
        if (now >= overrun_end_ms_)
        {
            Logger::getInstance()->log("RollerMech done: opt=%c, %lu ms this cycle, %d colour changes",
                                       sensors_[active_].name,
                                       static_cast<unsigned long>(now - cycle_start_ms_), color_changes_);
            state_ = State::IDLE;
            active_ = -1;
            overrun_end_ms_ = 0;
            pto_.stop();
            return;
        }
        break;
    }

    case State::SEEKING:
    {
        // Only the sensor that started the cycle can end it
        if (!roller_in_view(active_))
        {
            stop_cycle("roller left view");
            return;
        }
        const Color seen = read_color(active_);
        if (seen == target_)
        {
            overrun_end_ms_ = now + OVERRUN_MS;
            state_ = State::OVERRUN;
            Logger::getInstance()->log("RollerMech opt=%c sees %s, overrunning %lu ms",
                                       sensors_[active_].name, color_name(seen),
                                       static_cast<unsigned long>(OVERRUN_MS));
            break;
        }
        // UNKNOWN is the gap between bands mid-transition: neither a change nor a reset
        if (seen != Color::UNKNOWN && seen != last_color_)
        {
            ++color_changes_;
            Logger::getInstance()->log("RollerMech opt=%c colour %s -> %s (%d this cycle)",
                                       sensors_[active_].name, color_name(last_color_),
                                       color_name(seen), color_changes_);
            last_color_ = seen;
            last_change_ms_ = now;
            if (color_changes_ >= MAX_COLOR_CHANGES)
            {
                abort_cycle("colour keeps changing without reaching the target (fighting?)");
                return;
            }
        }
        else if (now - last_change_ms_ >= SEEK_STALL_MS)
        {
            abort_cycle("no colour change while spinning (not a roller, or jammed?)");
            return;
        }
        break;
    }

    case State::IDLE:
    {
        const int i = sensor_needing_turn();
        if (i < 0 || !count_cycle_start(i))
            return;
        active_ = i;
        last_color_ = read_color(i);
        cycle_start_ms_ = now;
        last_change_ms_ = now;
        color_changes_ = 0;
        Logger::getInstance()->log("RollerMech spin: opt=%c sees %s, want %s",
                                   sensors_[i].name, color_name(last_color_), color_name(target_));
        state_ = State::SEEKING;
        break;
    }
    }

    if (state_ != State::IDLE)
        pto_.run(Pto::Mode::INTAKE, drive_mv());
}
