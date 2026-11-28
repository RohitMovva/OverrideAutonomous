#pragma once

#include "hardware/enhanced_digital_out.hpp"
#include <cstdint>

/**
 * @brief Flipper: one piston fired for PULSE_MS, then retracted.
 *
 * Non-blocking: @ref fire extends the piston and @ref update retracts it once PULSE_MS
 * has passed, so the 10 ms control loop never waits on it. A fire while the piston is
 * still out is ignored rather than extending the pulse.
 */
class Flipper
{
public:
    /// How long the piston stays extended, ms. TUNE
    static constexpr uint32_t PULSE_MS = 500;

    explicit Flipper(EnhancedDigitalOut &piston);

    /// Extend the piston; it retracts on its own PULSE_MS later
    void fire();
    bool is_out() const { return out_; }

    /// Call every Config::DT ms
    void update();

private:
    EnhancedDigitalOut &piston_;
    bool out_ = false;
    uint32_t fired_ms_ = 0;
};
