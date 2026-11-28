#include "robot_runtime.hpp"
#include "chassis.hpp"
#include "mechanisms_pros_adapter.hpp"
#include "robot_config.hpp"
#include "pros/device.h"
#include "pros/imu.h"
#include "pros/rotation.h"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cerrno>
#include <algorithm>
namespace {
enum class Owner{none,driver,autonomous};
std::atomic<Owner> owner{Owner::none};
std::atomic<bool> ready{false},faulted{false},low_power{false};
std::atomic<unsigned> driver_beat{0};
std::atomic<int> left_command{0},right_command{0};
std::atomic<const char*> reason{"not initialized"};
pros::Mutex output_mutex,mechanism_mutex,transition_mutex;
robot::mechanisms::ProsHardware mechanism_hw(hw::lift_top,hw::lift_left,hw::lift_right,hw::lift_rotation,hw::toggle);
robot::mechanisms::Mechanisms mechanism_controller(mechanism_hw);
bool driver_mechanism_session=false,auton_mechanism_session=false;
// Leave combined autonomous mechanisms unqualified until on-site acceptance.
constexpr bool autonomous_mechanisms_qualified=false;
struct Lock {pros::Mutex& m;explicit Lock(pros::Mutex& mutex):m(mutex){m.take(TIMEOUT_MAX);}~Lock(){m.give();}};
bool driver_mode(){return !pros::competition::is_disabled()&&!pros::competition::is_autonomous();}
bool auton_mode(){return !pros::competition::is_disabled()&&pros::competition::is_autonomous();}
bool emergency_clear(){errno=0;const int c=hw::controller.is_connected();if(errno||(c!=1&&c!=2))return false;errno=0;const int a=hw::controller.get_digital(pros::E_CONTROLLER_DIGITAL_A);return !errno&&a==0;}
bool raw_zero(){const bool l=hw::left.pros::MotorGroup::move_voltage(0)==1;const bool r=hw::right.pros::MotorGroup::move_voltage(0)==1;left_command=right_command=0;hw::left.pros::MotorGroup::set_brake_mode_all(pros::MotorBrake::brake);hw::right.pros::MotorGroup::set_brake_mode_all(pros::MotorBrake::brake);return l&&r;}
void revoke(const char* why,bool latch){
    {Lock lock(output_mutex);owner=Owner::none;raw_zero();reason=why;if(latch)faulted=true;}
    robot::stop_mechanisms();
}
unsigned baseline_faults[22]{};
bool native_health(bool capture=false){
    for(int port:{6,4,3,2}){
        errno=0;const auto bits=pros::c::motor_get_faults(port);const int e=errno;
        const bool exception=low_power.load()&&(port==2||port==3)&&bits==2&&(capture||baseline_faults[port]==2);
        if(capture){baseline_faults[port]=bits;if(low_power)std::printf("LOW POWER BASELINE port=%d faults=%lu errno=%d\n",port,static_cast<unsigned long>(bits),e);}
        if(e||(bits!=0&&!exception)){std::printf("AUTON BLOCK port=%d faults=%lu errno=%d\n",port,static_cast<unsigned long>(bits),e);reason="motor fault";return false;}
        errno=0;const double t=pros::c::motor_get_temperature(port);if(errno||!std::isfinite(t)||t<0||t>=50){reason="motor temperature";return false;}
        errno=0;const auto ma=pros::c::motor_get_current_draw(port);if(errno||ma<0||ma>2000){reason="motor current";return false;}
    }
    return true;
}
void drain_native(){
    // Cancellation is not a join in 0.5.6. Keep output revoked while a synchronous
    // zero-speed stock motion obtains/releases the native motion mutex.
    chassis.cancelAllMotions();
    auto p=chassis.getPose();
    chassis.turnToHeading(std::isfinite(p.theta)?p.theta:0,1,{.maxSpeed=0},false);
}
void monitor(void*){
    for(;;){
        const auto mode=owner.load();
        if(mode!=Owner::none){
            if(!robot::sensors_healthy()){revoke("sensor failure",true);chassis.cancelAllMotions();}
            else if(mode==Owner::autonomous&&(!auton_mode()||!emergency_clear()||!native_health())){
                const char* cause=!auton_mode()?"competition mode":!emergency_clear()?"A/disconnected":reason.load();
                revoke(cause,false);chassis.cancelAllMotions();
            }else if(mode==Owner::driver&&(!driver_mode()||pros::millis()-driver_beat.load()>100)){
                revoke(driver_mode()?"driver heartbeat":"competition mode",driver_mode());
            }
        }
        {Lock lock(mechanism_mutex);if(auton_mechanism_session){if(owner!=Owner::autonomous||!mechanism_controller.auton_tick(pros::millis())){mechanism_controller.stop();auton_mechanism_session=false;}}}
        pros::delay(5);
    }
}
}
std::int32_t DriveMotors::move(std::int32_t command)const{
    Lock lock(output_mutex);
    if(owner!=Owner::autonomous||!auton_mode()||faulted||!emergency_clear())return PROS_ERR;
    // Only the explicitly selected supervised fault-2 option has a hardware envelope.
    if(low_power&&std::abs(command)>30){owner=Owner::none;reason="low-power envelope exceeded";raw_zero();return PROS_ERR;}
    const int result=pros::MotorGroup::move(command);
    (this==&hw::right?right_command:left_command)=command;
    if(result!=1){owner=Owner::none;faulted=true;reason="drive write";raw_zero();}
    return result;
}
std::int32_t DriveMotors::move_voltage(std::int32_t mv)const{
    Lock lock(output_mutex);
    if(owner!=Owner::autonomous||!auton_mode()||faulted||!emergency_clear())return PROS_ERR;
    if(low_power&&std::abs(mv)>2834){owner=Owner::none;reason="low-power envelope exceeded";raw_zero();return PROS_ERR;}
    const int result=pros::MotorGroup::move_voltage(mv);
    if(result!=1){owner=Owner::none;faulted=true;reason="drive write";raw_zero();}
    return result;
}
std::int32_t DriveMotors::set_brake_mode_all(pros::MotorBrake mode)const{
    Lock lock(output_mutex);if(owner!=Owner::autonomous||!auton_mode())return PROS_ERR;
    return pros::MotorGroup::set_brake_mode_all(mode);
}
std::int32_t DriveMotors::set_brake_mode_all(pros::motor_brake_mode_e_t mode)const{return set_brake_mode_all(static_cast<pros::MotorBrake>(mode));}
namespace robot {
bool sensors_healthy(){
    for(auto* group:{&hw::left,&hw::right})for(unsigned i=0;i<2;++i){
        errno=0;const auto gear=group->get_gearing(i);if(errno||gear!=pros::MotorGears::blue)return false;
        errno=0;const auto pos=group->get_position(i);if(errno||!std::isfinite(pos))return false;
        errno=0;const auto units=group->get_encoder_units(i);if(errno||units!=pros::MotorUnits::rotations)return false;
    }
    errno=0;const auto st=hw::imu.get_status();if(errno||st==pros::ImuStatus::error||hw::imu.is_calibrating())return false;
    errno=0;const double yaw=hw::imu.get_rotation();if(errno||!std::isfinite(yaw))return false;
    for(int port:{7,5}){errno=0;const auto p=pros::c::rotation_get_position(port);if(errno||p==PROS_ERR)return false;}
    const auto p=chassis.getPose();return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.theta);
}
void initialize_robot(){
    raw_zero();
    hw::left.pros::MotorGroup::set_brake_mode_all(pros::MotorBrake::brake);
    hw::right.pros::MotorGroup::set_brake_mode_all(pros::MotorBrake::brake);
    hw::vertical.set_reversed(false);hw::horizontal.set_reversed(false);
    // One calibration request, no LemLib fallback on a failed IMU.
    const bool already=hw::imu.is_calibrating();
    if(!already){errno=0;const auto result=hw::imu.reset();if(result!=1&&errno!=EAGAIN){reason="IMU reset failed";std::printf("INIT BLOCK %s\n",reason.load());return;}}
    const auto start=pros::millis();unsigned stable=0;
    while(pros::millis()-start<6000&&stable<5){pros::delay(50);errno=0;const auto status=hw::imu.get_status();const double yaw=hw::imu.get_rotation();stable=(!errno&&status!=pros::ImuStatus::error&&!hw::imu.is_calibrating()&&std::isfinite(yaw))?stable+1:0;}
    if(stable<5){reason="IMU calibration failed";std::printf("INIT BLOCK %s\n",reason.load());return;}
    // This is the ONLY odometry startup. Stock LemLib owns its 10ms task.
    chassis.calibrate(false);chassis.setPose(0,0,0);
    if(!sensors_healthy()){reason="startup sensor health";return;}
    while(pros::millis()<1500u)pros::delay(10);
    {Lock lock(mechanism_mutex);
        if(!mechanism_controller.initialize_driver_commissioning_once(true,pros::millis())){reason="startup lift/mechanism home";return;}
        mechanism_controller.authorize_autonomous({autonomous_mechanisms_qualified,autonomous_mechanisms_qualified,autonomous_mechanisms_qualified,autonomous_mechanisms_qualified,autonomous_mechanisms_qualified});
    }
    ready=true;reason="ready";
    static pros::Task service(monitor,nullptr,"robot safety/mechanisms");(void)service;
    std::printf("READY 2474V: stock LemLib odometry; P16 homed once; driver unchanged; autonomous uses src/autons.cpp\n");
}
void stop_mechanisms(){Lock lock(mechanism_mutex);mechanism_controller.stop();driver_mechanism_session=auton_mechanism_session=false;}
void disable_robot(){revoke("disabled",false);chassis.cancelAllMotions();}
bool begin_autonomous(bool low){
    Lock transition(transition_mutex);revoke("transition",false);drain_native();low_power=low;
    if(!ready||faulted||!auton_mode()||!emergency_clear()||!sensors_healthy()||!native_health(true))return false;
    {Lock lock(output_mutex);owner=Owner::autonomous;reason="running";}
    if(low)std::printf("SUPERVISED LOW POWER: faults 2 on P2/P3 retained; cap=30; no full-power clearance\n");
    {Lock lock(mechanism_mutex);auton_mechanism_session=autonomous_mechanisms_qualified&&mechanism_controller.begin(mechanisms::Mode::autonomous,pros::millis());}
    return true;
}
void finish_autonomous(){Lock transition(transition_mutex);revoke("routine finished",false);drain_native();}
bool autonomous_allowed(){return owner==Owner::autonomous&&auton_mode()&&!faulted;}
bool begin_driver(){
    Lock transition(transition_mutex);revoke("transition",false);drain_native();
    if(!ready||faulted||!driver_mode()||!sensors_healthy())return false;
    Lock lock(output_mutex);driver_beat=pros::millis();owner=Owner::driver;reason="driver";return true;
}
void driver_heartbeat(){driver_beat=pros::millis();}
bool driver_output(commissioning::DriveOutput out,bool coast){
    Lock lock(output_mutex);
    if(owner!=Owner::driver||!driver_mode()||faulted){raw_zero();return false;}
    const auto mode=out.active&&coast?pros::MotorBrake::coast:pros::MotorBrake::brake;
    if(hw::left.pros::MotorGroup::set_brake_mode_all(mode)!=1||hw::right.pros::MotorGroup::set_brake_mode_all(mode)!=1){faulted=true;reason="brake write";raw_zero();return false;}
    const bool l=hw::left.pros::MotorGroup::move_voltage(out.active?out.left:0)==1;
    if(!l||!driver_mode()){if(!l){faulted=true;reason="driver write";}raw_zero();return false;}
    const bool r=hw::right.pros::MotorGroup::move_voltage(out.active?out.right:0)==1;
    if(!r||!driver_mode()){if(!r){faulted=true;reason="driver write";}raw_zero();return false;}return true;
}
bool driver_mechanisms(mechanisms::DriverInput in,bool allowed,bool neutral){
    Lock lock(mechanism_mutex);
    if(!allowed||owner!=Owner::driver){if(driver_mechanism_session){driver_mechanism_session=false;return mechanism_controller.stop();}return mechanism_hw.write_lift({})&&mechanism_hw.write_toggle(0);}
    if(!driver_mechanism_session){if(!neutral)return true;if(!mechanism_controller.begin(mechanisms::Mode::driver,pros::millis()))return false;driver_mechanism_session=true;return true;}
    return mechanism_controller.driver_tick(in,pros::millis());
}
bool lift_to(double d,unsigned timeout,mechanisms::Finish finish){Lock lock(mechanism_mutex);return autonomous_allowed()&&auton_mechanism_session&&mechanism_controller.auton_target(d,timeout,finish,pros::millis());}
bool claw(bool open){Lock lock(mechanism_mutex);return autonomous_allowed()&&auton_mechanism_session&&mechanism_controller.auton_claw(open);}
bool toggle_for(unsigned duration){Lock lock(mechanism_mutex);return autonomous_allowed()&&auton_mechanism_session&&mechanism_controller.auton_toggle(duration,pros::millis());}
int native_command(bool right){return right?right_command.load():left_command.load();}
const char* stop_reason(){return reason.load();}
}
