#pragma once
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
namespace lemlib {struct TrackingWheel {TrackingWheel(pros::Rotation*,float,float,float){} TrackingWheel(pros::MotorGroup*,float,float,float){}float getDistanceTraveled(){return 0;}};}
