#include "motor_health.hpp"
#include "current_transient.hpp"
#include "telemetry_queue.hpp"
#include "continuity.hpp"
#include "mechanisms_pros_adapter.hpp"
#include "robot_config.hpp"
#include "pros/device.h"
#include "pros/adi.h"
#include "pros/misc.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"
#include <cerrno>
#include <cmath>
#include <limits>
namespace robot::mechanisms {
namespace r=robot_config::mechanisms;
namespace {
bool health_read_error=false;
motor_health::CurrentTransient mechanism_current_guard[22]{};
bool installed(int port,pros::c::v5_device_e_t expected){
    errno=0;auto type=pros::c::get_plugged_type(static_cast<std::uint8_t>(port));
    if(errno){errno=0;type=pros::c::get_plugged_type(static_cast<std::uint8_t>(port));}
    if(errno)health_read_error=true;return errno==0&&type==expected;
}
bool matches(pros::Motor& m, const r::MotorSpec& s, bool driver_optional_telemetry=false){
    errno=0;const int port=m.get_port();if(errno||port!=(s.native_reversed?-s.port:s.port)){health_read_error=errno!=0;return false;}
    if(!installed(s.port,pros::c::E_DEVICE_MOTOR))return false;
    errno=0;const auto gear=m.get_gearing();if(errno||gear!=s.cartridge){health_read_error=errno!=0;return false;}
    errno=0;const auto faults=pros::c::motor_get_faults(s.port);const int ef=errno||faults==unsigned(PROS_ERR);motor_health::danger(s.port,faults,!ef);
    errno=0;auto temperature=pros::c::motor_get_temperature(s.port);int et=errno;
    if(et||!std::isfinite(temperature)||temperature<0){errno=0;temperature=pros::c::motor_get_temperature(s.port);et=errno;}
    errno=0;const auto current=pros::c::motor_get_current_draw(s.port);const int ec=errno;
    const bool temp_valid=!et&&std::isfinite(temperature)&&temperature>=0;
    const bool current_valid=!ec&&current>=0&&current!=PROS_ERR;
    // Optional fault/current telemetry is not a motor command. Keep explicit
    // device/configuration, valid temperature, actual excessive current, and
    // bridge-overcurrent/unknown-report protection in all modes.
    (void)driver_optional_telemetry;
    const bool optional_missing=ef||!current_valid;
    if(!temp_valid)health_read_error=true;
    const unsigned now=pros::millis();
    double rpm=0;bool rpm_valid=false;
    if(current_valid&&current>motor_health::CurrentTransient::limit_ma){
        errno=0;rpm=pros::c::motor_get_actual_velocity(s.port);rpm_valid=!errno&&std::isfinite(rpm);
    }
    const bool current_stop=mechanism_current_guard[s.port].stop(current,current_valid,rpm,rpm_valid,now);
    if(current_valid&&current>2500&&!current_stop){
        static unsigned last_peak[22]{};
        if(!last_peak[s.port]||now-last_peak[s.port]>=500u){last_peak[s.port]=now;
            telemetry::printf("MECH CURRENT PEAK port=%d ma=%ld; native limit retained\n",s.port,(long)current);}
    }
    const bool safe=temp_valid&&temperature<50&&!current_stop&&!motor_health::blocking_report(faults,!ef)&&!motor_health::active(s.port);
    if(optional_missing&&safe){
        static unsigned last_optional[22]{}; const unsigned now=pros::millis();
        if(!last_optional[s.port]||now-last_optional[s.port]>=1000u){last_optional[s.port]=now;
            telemetry::printf("MECH OPTIONAL TELEMETRY MISSING port=%d fault_valid=%d current_valid=%d\n",s.port,(int)!ef,(int)current_valid);}
    }
    if(!safe){
        continuity::ledger.note(continuity::Code::mechanism_health,pros::millis(),continuity::Effect::degraded,s.port);
        static unsigned last[22]{}; const unsigned now=pros::millis();
        if(!last[s.port]||now-last[s.port]>=500u){last[s.port]=now;telemetry::printf("MECH BLOCK port=%d faults=%lu fault_error=%d temp=%.1f temp_error=%d current=%ld current_error=%d\n",s.port,(unsigned long)faults,ef,temperature,et,(long)current,ec);}
    }
    return safe;
}
template<class F> bool ok(F call){errno=0;const auto result=call();return result==1&&errno==0;}
template<class F> bool zero_retry(F call){for(unsigned i=0;i<3;++i)if(ok(call))return true;return false;}
}
Mode ProsHardware::mode(){if(pros::competition::is_disabled()!=0)return Mode::disabled;return pros::competition::is_autonomous()!=0?Mode::autonomous:Mode::driver;}
bool ProsHardware::healthy(){
    for(unsigned attempt=0;attempt<3;++attempt){
        health_read_error=false;
        const bool driver=mode()==Mode::driver;
        const bool a=matches(top_,r::lift_top,driver), b=matches(left_,r::lift_left,driver), c=matches(right_,r::lift_right,driver);
        const bool valid=a&&b&&c&&sensor_.get_port()==r::lift_rotation_port&&installed(r::lift_rotation_port,pros::c::E_DEVICE_ROTATION);
        if(valid)return true;
        // No autonomous continuation is inferred from a re-read. Stop/abort through its existing contract.
        if(mode()==Mode::autonomous||!health_read_error||motor_health::active(13)||motor_health::active(14)||motor_health::active(15) )return false;
        const bool lift_zero=write_lift({});
        if(!lift_zero)return false;
        if(attempt<2)pros::delay(10);
    }
    return false;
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
    for(unsigned i=0;i<3;++i){
        errno=0;const auto raw=sensor_.get_position();
        if(!errno&&raw!=PROS_ERR)return static_cast<double>(raw)*r::lift_sensor_sign/100.0/r::lift_sensor_degrees_per_mechanism_degree;
    }
    return std::numeric_limits<double>::quiet_NaN();
}
bool ProsHardware::write_lift(LiftOutput out){
    const bool invalid=out.power?(out.velocity||out.value< -config::down_power||out.value>config::up_power):out.velocity?(out.value< -config::down_rpm||out.value>config::up_rpm):(out.value< -config::voltage_cap||out.value>config::voltage_cap);
    const bool rejected=invalid||(out.value!=0&&(mode()==Mode::disabled||!healthy()));
    if(rejected)out={};
    auto write=[&](pros::Motor& m,int sign){if(!out.value)return zero_retry([&]{return m.move_voltage(0);});return ok([&]{return out.power?m.move(sign*out.value):out.velocity?m.move_velocity(sign*out.value):m.move_voltage(sign*out.value);});};
    const bool a=write(top_,r::lift_top.command_sign),b=write(left_,r::lift_left.command_sign),c=write(right_,r::lift_right.command_sign);
    const int logged=out.power?out.value*12000/127:out.value;
    motor_health::command(13,-logged,out.velocity?2:1,pros::millis(),a);motor_health::command(14,logged,out.velocity?2:1,pros::millis(),b);motor_health::command(15,-logged,out.velocity?2:1,pros::millis(),c);
    if(!a||!b||!c){zero_retry([&]{return top_.move_voltage(0);});zero_retry([&]{return left_.move_voltage(0);});zero_retry([&]{return right_.move_voltage(0);});}
    return !rejected&&a&&b&&c;
}
bool ProsHardware::write_toggle(int cmd){
    const bool rejected=cmd< -127||cmd>127||(cmd!=0&&(mode()==Mode::disabled||!matches(toggle_,r::toggle,mode()==Mode::driver)));
    if(rejected)cmd=0;
    const bool success=cmd?ok([&]{return toggle_.move(cmd*r::toggle.command_sign);}):zero_retry([&]{return toggle_.move_voltage(0);});
    motor_health::command(19,cmd*12000/127,1,pros::millis(),success);
    if(!success)zero_retry([&]{return toggle_.move_voltage(0);});
    return !rejected&&success;
}
bool ProsHardware::write_claw(bool open){
    // First explicit startup command may occur disabled. No constructor writes.
    if(claw_configured_&&mode()==Mode::disabled)return false;
    if(!claw_configured_){if(open||!ok([&]{return pros::c::adi_port_set_config(r::claw_adi_port,pros::E_ADI_DIGITAL_OUT);}))return false;claw_configured_=true;}
    return ok([&]{return pros::c::adi_port_set_value(r::claw_adi_port,open==r::source_claw_open_output?1:0);});
}
}
