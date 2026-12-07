#include "robot_runtime.hpp"
#include "motion_log.hpp"
#include "chassis.hpp"
#include "mechanisms_pros_adapter.hpp"
#include "robot_config.hpp"
#include "pros/device.h"
#include "pros/imu.h"
#include "pros/rotation.h"
#include "imu_readiness.hpp"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cerrno>
#include <algorithm>
namespace {
enum class Owner{none,driver,autonomous};
std::atomic<Owner> owner{Owner::none};
std::atomic<bool> ready{false},faulted{false},low_power{false};
std::atomic<unsigned> driver_beat{0},low_power_started{0};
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
bool low_power_expired(){return low_power.load()&&pros::millis()-low_power_started.load()>=4000u;}
bool emergency_clear(){errno=0;const int c=hw::controller.is_connected();if(errno||(c!=1&&c!=2))return false;errno=0;const int a=hw::controller.get_digital(pros::E_CONTROLLER_DIGITAL_A);return !errno&&a==0;}
bool raw_zero(){const bool l=hw::left.pros::MotorGroup::move_voltage(0)==1;const bool r=hw::right.pros::MotorGroup::move_voltage(0)==1;left_command=right_command=0;hw::left.pros::MotorGroup::set_brake_mode_all(pros::MotorBrake::brake);hw::right.pros::MotorGroup::set_brake_mode_all(pros::MotorBrake::brake);return l&&r;}
void revoke(const char* why,bool latch){
    {Lock lock(output_mutex);owner=Owner::none;raw_zero();reason=why;if(latch)faulted=true;}
    robot::stop_mechanisms();
}
unsigned baseline_faults[22]{};
bool native_health(bool capture=false){
    if(!autonomous_mechanisms_qualified){
        const double lift=mechanism_hw.lift_position();

        if(!std::isfinite(lift)||std::abs(lift)>3.0){
            reason="lift not at home";
            return false;
        }
    }

    for(int port:{6,4,3,2}){
        errno=0;
        const auto bits=pros::c::motor_get_faults(port);

        if(errno){
            reason="motor communication";
            return false;
        }

        // Report motor fault changes without cancelling autonomous.
        if(capture||baseline_faults[port]!=bits){
            if(bits!=0){
                std::printf(
                    "MOTOR WARNING port=%d faults=%lu\n",
                    port,
                    static_cast<unsigned long>(bits)
                );
            }

            baseline_faults[port]=bits;
        }

        errno=0;
        const double t=pros::c::motor_get_temperature(port);

        if(errno||!std::isfinite(t)||t<0||t>=50){
            reason="motor temperature";
            return false;
        }

        errno=0;
        const auto ma=pros::c::motor_get_current_draw(port);

        if(errno||ma<0||ma>2000){
            reason="motor current";
            return false;
        }
    }

    return true;
}

void route_recorder(void*){
    bool recording = false;
    bool previous_r2 = true;

    unsigned start = 0;
    unsigned last_sample = 0;
    unsigned waypoint = 0;

    for(;;){
        const unsigned now = pros::millis();

        const bool active =
            ready.load() &&
            !faulted.load() &&
            owner.load() == Owner::driver &&
            driver_mode();

        if(!active){
            if(recording){
                std::printf("ROUTE END\n");
            }

            recording = false;
            previous_r2 = true;
            pros::delay(20);
            continue;
        }

        if(!recording){
            recording = true;
            start = now;
            last_sample = now - 100;
            waypoint = 0;
            previous_r2 = true;

            std::printf("ROUTE START units=inches,degrees\n");
        }

        errno = 0;
        const int r2 = hw::controller.get_digital(
            pros::E_CONTROLLER_DIGITAL_R2
        );

        const bool button_valid =
            !errno && (r2 == 0 || r2 == 1);

        const bool mark =
            button_valid && r2 == 1 && !previous_r2;

        previous_r2 = !button_valid || r2 == 1;

        if(now - last_sample >= 100 || mark){
            last_sample = now;

            const auto pose = chassis.getPose();
            const double lift = mechanism_hw.lift_position();

            const char* claw_state = "UNKNOWN";

            if(mechanism_mutex.take(0)){
                const auto status = mechanism_controller.status();

                if(status.claw_known){
                    claw_state = status.claw_open
                        ? "OPEN" : "CLOSED";
                }

                mechanism_mutex.give();
            }

            const bool valid =
                std::isfinite(pose.x) &&
                std::isfinite(pose.y) &&
                std::isfinite(pose.theta) &&
                std::isfinite(lift);

            if(mark) ++waypoint;

            motion_log::publish_driver_sample(pose.x, pose.y, pose.theta, lift,
                claw_state, now - start, waypoint, valid);

            std::printf(
                "ROUTE %s id=%u ms=%u valid=%d "
                "x=%.3f y=%.3f h=%.2f lift=%.2f claw=%s\n",
                mark ? "WAYPOINT" : "SAMPLE",
                waypoint,
                now - start,
                valid ? 1 : 0,
                pose.x,
                pose.y,
                pose.theta,
                lift,
                claw_state
            );
        }

        pros::delay(20);
    }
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
        if(owner.load()!=Owner::none){
            Lock transition(transition_mutex);
            const auto mode=owner.load();
            if(mode!=Owner::none){
                // Driver loop already validates its feedback every tick; don't duplicate those reads here.
                const bool sensor_ok=mode!=Owner::autonomous||robot::sensors_healthy();
                const bool auton_ok=mode!=Owner::autonomous||(auton_mode()&&emergency_clear()&&!low_power_expired()&&native_health());
                const bool driver_ok=mode!=Owner::driver||(driver_mode()&&pros::millis()-driver_beat.load()<=100);
                if(!sensor_ok||!auton_ok||!driver_ok){
                    const char* cause=!sensor_ok?"sensor failure":!auton_ok?(!auton_mode()?"competition mode":!emergency_clear()?"A/disconnected":low_power_expired()?"low-power deadline":reason.load()):driver_mode()?"driver heartbeat":"competition mode";
                    revoke(cause,!sensor_ok||(mode==Owner::driver&&driver_mode()&&!driver_ok));
                    if(mode==Owner::autonomous)chassis.cancelAllMotions();
                }
            }
        }
        {
            Lock transition(transition_mutex);
            bool mechanism_failed = false;

            {
                Lock lock(mechanism_mutex);

                if(auton_mechanism_session){
                    if(owner.load() != Owner::autonomous){
                        mechanism_controller.stop();
                        auton_mechanism_session = false;
                    }
                    else if(!mechanism_controller.auton_tick(
                        pros::millis())){
                        mechanism_controller.stop();
                        auton_mechanism_session = false;
                        mechanism_failed = true;
                    }
                }
            }

            if(mechanism_failed){
                revoke("autonomous mechanism failure", true);
                chassis.cancelAllMotions();
            }
        }
        pros::delay(5);
    }
}
}
std::int32_t DriveMotors::move(std::int32_t command)const{
    Lock lock(output_mutex);
    if(owner!=Owner::autonomous||!auton_mode()||faulted||!emergency_clear()||low_power_expired())return PROS_ERR;
    // Only the explicitly selected supervised fault-2 option has a hardware envelope.
    if(low_power&&(command < -30||command > 30)){owner=Owner::none;reason="low-power envelope exceeded";raw_zero();return PROS_ERR;}
    const int result=pros::MotorGroup::move(command);
    (this==&hw::right?right_command:left_command)=command;
    if(result!=1){owner=Owner::none;faulted=true;reason="drive write";raw_zero();}
    return result;
}
std::int32_t DriveMotors::move_voltage(std::int32_t mv)const{
    Lock lock(output_mutex);
    if(owner!=Owner::autonomous||!auton_mode()||faulted||!emergency_clear()||low_power_expired())return PROS_ERR;
    if(low_power&&(mv < -2834||mv > 2834)){owner=Owner::none;reason="low-power envelope exceeded";raw_zero();return PROS_ERR;}
    const int result=pros::MotorGroup::move_voltage(mv);
    if(result!=1){owner=Owner::none;faulted=true;reason="drive write";raw_zero();}
    else (this==&hw::right?right_command:left_command)=static_cast<int>(std::lround(mv*127.0/12000.0));
    return result;
}
std::int32_t DriveMotors::brake()const{
    Lock lock(output_mutex);
    if(owner!=Owner::autonomous||!auton_mode()||faulted||!emergency_clear()||low_power_expired())return PROS_ERR;
    const int result=pros::MotorGroup::brake();
    if(result!=1){owner=Owner::none;faulted=true;reason="swing brake write";raw_zero();}
    else (this==&hw::right?right_command:left_command)=0;
    return result;
}
std::int32_t DriveMotors::set_brake_mode_all(pros::MotorBrake mode)const{
    Lock lock(output_mutex);if(owner!=Owner::autonomous||!auton_mode()||faulted||!emergency_clear()||low_power_expired())return PROS_ERR;
    const int result=pros::MotorGroup::set_brake_mode_all(mode);
    if(result!=1){owner=Owner::none;faulted=true;reason="native brake mode write";raw_zero();}
    return result;
}
std::int32_t DriveMotors::set_brake_mode_all(pros::motor_brake_mode_e_t mode)const{return set_brake_mode_all(static_cast<pros::MotorBrake>(mode));}
namespace robot {
bool sensors_healthy(){
    for(auto* group:{&hw::left,&hw::right})for(unsigned i=0;i<2;++i){
        const int expected=group==&hw::left?robot_config::drive::left_ports[i]:robot_config::drive::right_ports[i];
        errno=0;if(group->get_port(i)!=expected||errno)return false;
        errno=0;const auto gear=group->get_gearing(i);if(errno||gear!=pros::MotorGears::blue)return false;
        errno=0;const auto pos=group->get_position(i);if(errno||!std::isfinite(pos))return false;
        errno=0;const auto units=group->get_encoder_units(i);if(errno||units!=pros::MotorUnits::rotations)return false;
    }
    errno=0;const auto st=pros::c::imu_get_status(20);if(errno||!commissioning::imu_status_ready(static_cast<unsigned>(st)))return false;
    errno=0;const double yaw=hw::imu.get_rotation();if(errno||!std::isfinite(yaw))return false;
    for(int port:{7,5}){errno=0;const auto p=pros::c::rotation_get_position(port);if(errno||p==PROS_ERR)return false;}
    const auto p=chassis.getPose();return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.theta);
}
void initialize_robot(){
    static bool attempted=false;
    if(attempted)return;attempted=true;
    const auto block=[](const char* msg){reason=msg;std::printf("INIT BLOCK %s\n",msg);std::fflush(stdout);};
    std::printf("2474V BOOT: keep stationary; lift physically at verified home\n");
    bool observed_calibration=false;
    const auto observe=[&](){errno=0;const auto status=static_cast<unsigned>(pros::c::imu_get_status(20));
        if(errno||status>=0xffu)return false;
        observed_calibration=observed_calibration||(status&1u)!=0;return true;};
    const auto installed=[](int port,pros::c::v5_device_e_t type){errno=0;return pros::c::get_plugged_type(port)==type&&!errno;};
    const auto discovered=[&](){
        bool ok=true;
        for(int port:{6,4,3,2,13,14,15,19})ok=installed(port,pros::c::E_DEVICE_MOTOR)&&ok;
        for(int port:{7,5,16})ok=installed(port,pros::c::E_DEVICE_ROTATION)&&ok;
        return installed(20,pros::c::E_DEVICE_IMU)&&ok;
    };
    const auto discovery_start=pros::millis();
    while(pros::millis()-discovery_start<2000u){observe();if(discovered())break;pros::delay(25);}
    if(!discovered()){block("device discovery");return;}
    if(!raw_zero()){block("drive zero");return;}
    for(auto* group:{&hw::left,&hw::right}){
        if(group->set_gearing_all(pros::MotorGears::blue)!=1||group->set_encoder_units_all(pros::MotorUnits::rotations)!=1||group->tare_position_all()!=1){block("drive configuration");return;}
    }
    if(hw::vertical.set_reversed(false)!=1||hw::horizontal.set_reversed(false)!=1){block("tracking direction");return;}
    // Restore the previously working EAGAIN handling. No second accepted IMU reset.
    observe();bool reset_accepted=false;
    for(unsigned attempt=0;attempt<3&&!observed_calibration&&!reset_accepted;++attempt){
        observe();if(observed_calibration)break;
        errno=0;const int result=hw::imu.reset();const int error=errno;
        if(result==1&&!error){reset_accepted=true;break;}
        if(error!=EAGAIN){block("IMU reset failed");return;}
        const auto retry=pros::millis();
        while(pros::millis()-retry<400u&&!observed_calibration){observe();if(!observed_calibration)pros::delay(25);}
    }
    if(!observed_calibration&&!reset_accepted){block("IMU reset not confirmed");return;}
    const auto start=pros::millis();unsigned stable=0;
    while(pros::millis()-start<6000&&stable<5){
        pros::delay(50);errno=0;const auto status=static_cast<unsigned>(pros::c::imu_get_status(20));const bool status_ok=!errno&&commissioning::imu_status_ready(status);
        errno=0;const double yaw=hw::imu.get_rotation();stable=status_ok&&!errno&&std::isfinite(yaw)?stable+1:0;
    }
    if(stable<5){block("IMU calibration failed");return;}
    if(pros::c::imu_tare_rotation(20)!=1){block("IMU tare failed");return;}
    // ONLY odometry startup. LemLib creates its fallback tracker and owns the update task.
    chassis.calibrate(false);pros::delay(50);chassis.setPose(0,0,0);
    if(!sensors_healthy()){block("startup sensor health");return;}
    while(pros::millis()<1500u)pros::delay(10);
    {Lock lock(mechanism_mutex);
        if(!mechanism_controller.initialize_driver_startup_once(true,pros::millis())){block("startup lift/mechanism home");return;}
        mechanism_controller.authorize_autonomous({autonomous_mechanisms_qualified,autonomous_mechanisms_qualified,autonomous_mechanisms_qualified,autonomous_mechanisms_qualified,autonomous_mechanisms_qualified});
    }
    ready=true;reason="ready";
    static pros::Task service(monitor,nullptr,"robot safety/mechanisms");(void)service;
    static pros::Task recorder(
    route_recorder,
    nullptr,
    TASK_PRIORITY_DEFAULT - 1,
    TASK_STACK_DEPTH_DEFAULT,
    "route recorder"
);
(void)recorder;
    std::printf("READY 2474V: stock LemLib odometry; P16 homed once; driver unchanged; autonomous uses src/autons.cpp\n");
}
void stop_mechanisms(){
    Lock lock(mechanism_mutex);
    mechanism_controller.stop();
    driver_mechanism_session=false;
    auton_mechanism_session=false;
}
void disable_robot(){Lock transition(transition_mutex);if(!ready)return;revoke("disabled",false);chassis.cancelAllMotions();}
bool begin_autonomous(bool low){
    Lock transition(transition_mutex);
    if(!ready||faulted)return false;
    revoke("transition",false);drain_native();low_power=low;
    if(!auton_mode()){reason="not autonomous";return false;}
    if(!emergency_clear()){reason="A/disconnected";return false;}
    if(!sensors_healthy()){reason="sensor health";return false;}
    if(!native_health(true))return false;
    {Lock lock(output_mutex);low_power_started=pros::millis();owner=Owner::autonomous;reason="running";}
    if(low)std::printf("SUPERVISED LOW POWER: faults 2 on P2/P3 retained; cap=30; no full-power clearance\n");
    {Lock lock(mechanism_mutex);auton_mechanism_session=autonomous_mechanisms_qualified&&mechanism_controller.begin(mechanisms::Mode::autonomous,pros::millis());}
    return true;
}
void finish_autonomous(){Lock transition(transition_mutex);revoke("routine finished",false);drain_native();}
bool autonomous_allowed(){return owner==Owner::autonomous&&auton_mode()&&!faulted;}
bool begin_driver(){
    Lock transition(transition_mutex);
    if(!ready||faulted){std::printf("DRIVER BLOCK %s\n",reason.load());return false;}
    revoke("transition",false);drain_native();
    if(!driver_mode()||!sensors_healthy()){reason="driver mode/sensor health";std::printf("DRIVER BLOCK %s\n",reason.load());return false;}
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
