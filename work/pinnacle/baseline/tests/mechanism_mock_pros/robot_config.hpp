#pragma once
#include "pros/motors.hpp"
namespace robot_config::mechanisms{
struct MotorSpec{int port;pros::v5::MotorGears cartridge;bool native_reversed;int command_sign;};
inline constexpr MotorSpec lift_top{13,pros::v5::MotorGears::green,false,-1},lift_left{14,pros::v5::MotorGears::green,false,1},lift_right{15,pros::v5::MotorGears::green,false,-1},toggle{19,pros::v5::MotorGears::green,true,-1};
inline constexpr int lift_rotation_port=16;inline constexpr bool lift_rotation_native_reversed=false;inline constexpr double lift_sensor_sign=1,lift_sensor_degrees_per_mechanism_degree=1;inline constexpr char claw_adi_port='H';inline constexpr bool source_claw_open_output=true;
}
