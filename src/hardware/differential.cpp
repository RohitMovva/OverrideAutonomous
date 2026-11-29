#include "hardware/differential.hpp"
#include "utilities/logger.hpp"
#include "pros/rtos.hpp"
#include <cmath>

const char *Differential::owner_name(Owner o)
{
    switch (o)
    {
    case Owner::NONE:   return "NONE";
    case Owner::LIFT:   return "LIFT";
    case Owner::INTAKE: return "INTAKE";
    case Owner::TURN:   return "TURN";
    }
    return "?";
}

Differential::Differential(pros::Motor &m1, pros::Motor &m2)
    : m1_(m1), m2_(m2)
{
}

void Differential::initialize()
{
    for (pros::Motor *m : {&m1_, &m2_})
    {
        // COAST: a zero command must not engage the motors' own position hold, which
        // would stop the lift dead at the end of a slew; the lift's hold is Lift's PID
        m->set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
        m->set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
        m->tare_position();
    }
    owner_ = Owner::NONE;
    Logger::getInstance()->log("Differential initialized (intake direction %+d)", INTAKE_DIRECTION);
}

void Differential::lift_voltage(int millivolts)
{
    owner_ = Owner::LIFT;
    m1_.move_voltage(millivolts);
    m2_.move_voltage(millivolts);
    last_m1_mv_ = last_m2_mv_ = millivolts;
}

void Differential::lift_velocity(int rpm)
{
    owner_ = Owner::LIFT;
    m1_.move_velocity(rpm);
    m2_.move_velocity(rpm);
    last_m1_mv_ = m1_.get_voltage();
    last_m2_mv_ = m2_.get_voltage();
}

void Differential::release_lift()
{
    if (owner_ != Owner::LIFT)
        return;
    owner_ = Owner::NONE;
    m1_.move_voltage(0);
    m2_.move_voltage(0);
    last_m1_mv_ = last_m2_mv_ = 0;
}

void Differential::intake_voltage(int millivolts)
{
    if (owner_ == Owner::LIFT || owner_ == Owner::TURN)
        return;
    const int mv = INTAKE_DIRECTION * millivolts;
    m1_.move_voltage(mv);
    m2_.move_voltage(-mv);
    last_m1_mv_ = mv;
    last_m2_mv_ = -mv;
    owner_ = millivolts != 0 ? Owner::INTAKE : Owner::NONE;
}

bool Differential::intake_turn(double motor_deg, int rpm)
{
    if (owner_ == Owner::LIFT)
        return false;
    const double d = INTAKE_DIRECTION * motor_deg;
    if (owner_ == Owner::TURN)
    {
        // A press while turning adds on, like RollerMech's old stacking presses
        turn_m1_target_ += d;
        turn_m2_target_ -= d;
    }
    else
    {
        turn_m1_target_ = m1_.get_position() + d;
        turn_m2_target_ = m2_.get_position() - d;
    }
    owner_ = Owner::TURN;
    m1_.move_absolute(turn_m1_target_, rpm);
    m2_.move_absolute(turn_m2_target_, rpm);
    return true;
}

double Differential::lift_position_deg() const
{
    return 0.5 * (m1_.get_position() + m2_.get_position());
}

double Differential::lift_rpm() const
{
    return 0.5 * (m1_.get_actual_velocity() + m2_.get_actual_velocity());
}

int Differential::lift_measured_mv() const
{
    return (m1_.get_voltage() + m2_.get_voltage()) / 2;
}

double Differential::lift_torque_nm() const
{
    return m1_.get_torque() + m2_.get_torque();
}

int Differential::current_ma() const
{
    return m1_.get_current_draw() + m2_.get_current_draw();
}

double Differential::temperature_c() const
{
    return std::fmax(m1_.get_temperature(), m2_.get_temperature());
}

void Differential::update()
{
    if (owner_ == Owner::TURN &&
        std::fabs(m1_.get_position() - turn_m1_target_) <= TURN_TOLERANCE_DEG &&
        std::fabs(m2_.get_position() - turn_m2_target_) <= TURN_TOLERANCE_DEG)
    {
        Logger::getInstance()->log("Differential turn done");
        owner_ = Owner::NONE;
        m1_.move_voltage(0);
        m2_.move_voltage(0);
        last_m1_mv_ = last_m2_mv_ = 0;
    }
    const uint32_t now = pros::millis();
    if (owner_ != Owner::NONE || now - last_log_ms_ >= LOG_PERIOD_MS)
    {
        last_log_ms_ = now;
        log_state();
    }
}

// DIFFCTL owner=<name> cmd1=<mV> cmd2=<mV> mv1=<mV> mv2=<mV> rpm1=<rpm> rpm2=<rpm>
//         ma1=<mA> ma2=<mA> t1=<Nm> t2=<Nm> deg1=<deg> deg2=<deg>
// cmd = what this class last sent (velocity / position moves: the motor's own voltage),
// the rest are each motor's readings. tests/log_analysis/liftctl.py reads the line.
void Differential::log_state()
{
    Logger::getInstance()->log("DIFFCTL owner=%s cmd1=%d cmd2=%d mv1=%d mv2=%d rpm1=%.1f rpm2=%.1f "
                               "ma1=%d ma2=%d t1=%.3f t2=%.3f deg1=%.1f deg2=%.1f",
                               owner_name(owner_), last_m1_mv_, last_m2_mv_,
                               static_cast<int>(m1_.get_voltage()), static_cast<int>(m2_.get_voltage()),
                               m1_.get_actual_velocity(), m2_.get_actual_velocity(),
                               static_cast<int>(m1_.get_current_draw()), static_cast<int>(m2_.get_current_draw()),
                               m1_.get_torque(), m2_.get_torque(), m1_.get_position(), m2_.get_position());
}
