#include "mechanisms_pros_adapter.hpp"
#include "robot_config.hpp"
#include "pros/device.h"
#include "pros/adi.h"
#include "pros/misc.hpp"
#include "pros/error.h"
#include <cerrno>
#include <cmath>
#include <limits>
namespace robot::mechanisms {
namespace r=robot_config::mechanisms;
namespace {
bool installed(int port,pros::c::v5_device_e_t expected){errno=0;const auto type=pros::c::get_plugged_type(static_cast<std::uint8_t>(port));return errno==0&&type==expected;}
bool matches(pros::Motor& m, const r::MotorSpec& s){
    errno=0;const int port=m.get_port();if(errno||port!=(s.native_reversed?-s.port:s.port))return false;
    if(!installed(s.port,pros::c::E_DEVICE_MOTOR))return false;
    errno=0;const auto gear=m.get_gearing();return errno==0&&gear==s.cartridge;
}
template<class F> bool ok(F call){errno=0;const auto result=call();return result==1&&errno==0;}
}
Mode ProsHardware::mode(){if(pros::competition::is_disabled()!=0)return Mode::disabled;return pros::competition::is_autonomous()!=0?Mode::autonomous:Mode::driver;}
bool ProsHardware::healthy(){
    return matches(top_,r::lift_top)&&matches(left_,r::lift_left)&&matches(right_,r::lift_right)&&matches(toggle_,r::toggle)&&
        sensor_.get_port()==r::lift_rotation_port&&installed(r::lift_rotation_port,pros::c::E_DEVICE_ROTATION);
}
bool ProsHardware::prepare_lift(){
    const bool a=ok([&]{return top_.set_brake_mode(pros::v5::MotorBrake::brake);});
    const bool b=ok([&]{return left_.set_brake_mode(pros::v5::MotorBrake::brake);});
    const bool c=ok([&]{return right_.set_brake_mode(pros::v5::MotorBrake::brake);});
    const bool d=ok([&]{return sensor_.set_reversed(r::lift_rotation_native_reversed);});
    errno=0;const auto reverse=sensor_.get_reversed();return a&&b&&c&&d&&errno==0&&reverse==0;
}
bool ProsHardware::reset_lift_position(){if(reset_attempted_)return false;reset_attempted_=true;return ok([&]{return sensor_.reset_position();});}
double ProsHardware::lift_position(){
    errno=0;const auto raw=sensor_.get_position();if(errno||raw==PROS_ERR)return std::numeric_limits<double>::quiet_NaN();
    return static_cast<double>(raw)*r::lift_sensor_sign/100.0/r::lift_sensor_degrees_per_mechanism_degree;
}
bool ProsHardware::write_lift(LiftOutput out){
    const bool invalid=out.velocity?(out.value< -config::down_rpm||out.value>config::up_rpm):(out.value< -config::voltage_cap||out.value>config::voltage_cap);
    const bool rejected=invalid||(out.value!=0&&(mode()==Mode::disabled||!healthy()));
    if(rejected)out={};
    auto write=[&](pros::Motor& m,int sign){return ok([&]{return out.velocity&&out.value!=0?m.move_velocity(sign*out.value):m.move_voltage(sign*out.value);});};
    const bool a=write(top_,r::lift_top.command_sign),b=write(left_,r::lift_left.command_sign),c=write(right_,r::lift_right.command_sign);
    if(!a||!b||!c){ok([&]{return top_.move_voltage(0);});ok([&]{return left_.move_voltage(0);});ok([&]{return right_.move_voltage(0);});}
    return !rejected&&a&&b&&c;
}
bool ProsHardware::write_toggle(int cmd){
    const bool rejected=cmd< -127||cmd>127||(cmd!=0&&(mode()==Mode::disabled||!matches(toggle_,r::toggle)));
    if(rejected)cmd=0;
    const bool success=ok([&]{return cmd?toggle_.move(cmd*r::toggle.command_sign):toggle_.move_voltage(0);});
    if(!success)ok([&]{return toggle_.move_voltage(0);});
    return !rejected&&success;
}
bool ProsHardware::write_claw(bool open){
    // First explicit startup command may occur disabled. No constructor writes.
    if(claw_configured_&&mode()==Mode::disabled)return false;
    if(!claw_configured_){if(open||!ok([&]{return pros::c::adi_port_set_config(r::claw_adi_port,pros::E_ADI_DIGITAL_OUT);}))return false;claw_configured_=true;}
    return ok([&]{return pros::c::adi_port_set_value(r::claw_adi_port,open==r::source_claw_open_output?1:0);});
}
}
