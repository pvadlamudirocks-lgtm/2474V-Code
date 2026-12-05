#pragma once
#include <array>
#include <cstdint>
#include "pros/motor_group.hpp"
// Host-test fixture only. Matches the audited four drive ports; never used in the V5 build.
namespace robot_config::drive {
inline constexpr std::array<std::int8_t,2> left_ports{-6,4};
inline constexpr std::array<std::int8_t,2> right_ports{-3,2};
inline constexpr auto cartridge=pros::MotorGears::blue;
}
#include "pros/motors.hpp"
namespace robot_config::mechanisms{
struct MotorSpec{int port;pros::v5::MotorGears cartridge;bool native_reversed;int command_sign;};
inline constexpr MotorSpec lift_top{13,pros::v5::MotorGears::green,false,-1},lift_left{14,pros::v5::MotorGears::green,false,1},lift_right{15,pros::v5::MotorGears::green,false,-1},toggle{19,pros::v5::MotorGears::green,true,-1};
inline constexpr int lift_rotation_port=16;inline constexpr bool lift_rotation_native_reversed=false;inline constexpr double lift_sensor_sign=1,lift_sensor_degrees_per_mechanism_degree=1;inline constexpr char claw_adi_port='H';inline constexpr bool source_claw_open_output=true;
}

namespace robot_config::odometry { inline constexpr int vertical_port=7,horizontal_port=5,imu_port=20; }
