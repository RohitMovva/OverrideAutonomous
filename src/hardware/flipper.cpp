#include "hardware/flipper.hpp"
#include "utilities/logger.hpp"
#include "pros/rtos.hpp"

Flipper::Flipper(EnhancedDigitalOut &piston)
    : piston_(piston)
{
}

void Flipper::fire()
{
    if (out_)
        return;
    piston_.set_state(true);
    out_ = true;
    fired_ms_ = pros::millis();
    Logger::getInstance()->log("Flipper fired");
}

void Flipper::update()
{
    if (out_ && pros::millis() - fired_ms_ >= PULSE_MS)
    {
        piston_.set_state(false);
        out_ = false;
        Logger::getInstance()->log("Flipper retracted");
    }
}
