#pragma once
#include "pros/motor_group.hpp"
// Stock LemLib outputs pass through this hardware adapter only. It changes no
// navigation algorithms; revoked native writes (including zero) cannot touch driver output.
class DriveMotors final:public pros::MotorGroup {
public:
    using pros::MotorGroup::MotorGroup;
    std::int32_t move(std::int32_t command)const override;
    std::int32_t move_voltage(std::int32_t mv)const override;
    std::int32_t brake()const override;
    std::int32_t set_brake_mode_all(pros::MotorBrake mode)const override;
    std::int32_t set_brake_mode_all(pros::motor_brake_mode_e_t mode)const override;
};
