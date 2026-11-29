#pragma once

#include "hardware/differential.hpp"
#include <cstdint>

/**
 * @brief Intake on the intake side of the differential (the two motors turning opposite
 * ways), which also turns the roller geared to it.
 *
 * The lift has priority (Differential, OWNERSHIP): while it owns the motors the intake
 * keeps its commanded state but does not run, and runs again once the lift rests on the
 * bottom. Driver control also clears the R1 toggle whenever the lift is commanded, so
 * letting go of L1 / L2 does not restart the intake underneath the driver.
 *
 * State codes match the auton action-point convention:
 *   0 = stop, 1 = intake, 2 = outtake
 */
class Intake
{
public:
    static constexpr int MAX_VOLTAGE = 12000;
    /// Intake output speed, rpm. PLACEHOLDER (unknown gearing); not used for control yet
    static constexpr double OUTPUT_RPM = 600.0;

    explicit Intake(Differential &differential);

    void set_state(int state);
    int get_state() const { return state_; }

    /// Call every Config::DT ms, after Lift::update (which claims or releases the motors)
    void update();

private:
    Differential &diff_;
    int state_ = 0;
};
