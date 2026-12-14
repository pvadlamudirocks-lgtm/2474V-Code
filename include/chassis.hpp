#pragma once
#include "lemlib/api.hpp"
#include "drive_motors.hpp"
#include "pros/rotation.hpp"
#include "pros/imu.hpp"
#include "pros/misc.hpp"
namespace hw {
extern DriveMotors left,right;
extern pros::Imu imu;
extern pros::Rotation vertical,horizontal;
// Derived from actual Chassis sensor wiring, not an independent enable flag.
bool horizontal_tracking_required();
extern pros::Controller controller;
extern pros::Motor lift_top,lift_left,lift_right,toggle;
extern pros::Rotation lift_rotation;
}
extern lemlib::Chassis chassis;
// All live navigation tuning is in src/chassis.cpp. No extra build flags.
