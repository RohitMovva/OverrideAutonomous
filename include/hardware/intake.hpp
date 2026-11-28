#pragma once

#include "pros/motor_group.hpp"
#include <cstdint>

/**
 * @brief Intake on its own motor (a group, so a second motor is a main.cpp change only).
 *
 * State codes match the auton action-point convention:
 *   0 = stop, 1 = intake, 2 = outtake
 */
class Intake
{
public:
    static constexpr int MAX_VOLTAGE = 12000;

    explicit Intake(pros::MotorGroup &motors);

    void set_state(int state);
    int get_state() const { return state_; }

    /// Call every Config::DT ms
    void update();

private:
    pros::MotorGroup &motors_;
    int state_ = 0;
};
