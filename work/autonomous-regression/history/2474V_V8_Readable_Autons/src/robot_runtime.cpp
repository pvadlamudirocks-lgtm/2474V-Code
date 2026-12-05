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
enum class Owner{none,driver,autonomous,lift_test};
std::atomic<Owner> owner{Owner::none};
std::atomic<bool> ready{false},faulted{false},low_power{false};
std::atomic<unsigned> driver_beat{0},low_power_started{0};
std::atomic<unsigned> lift_test_beat{0},lift_test_started{0};
std::atomic<bool> pinnacle_active{false};
constexpr unsigned pinnacle_deadline_ms=15000;
constexpr unsigned lift_test_deadline_ms=12000;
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
    {Lock lock(output_mutex);owner=Owner::none;pinnacle_active=false;raw_zero();reason=why;if(latch)faulted=true;}
    robot::stop_mechanisms();
}
unsigned baseline_faults[22]{};
// Trace mode uses the smart motor's existing current limit instead of the
// extra 2000 mA application trip. Retain invalid telemetry and thermal stops.
unsigned last_drive_current_log[22]{};
bool drive_current_warning[22]{};
bool native_health(bool capture=false,bool open_trace=false){
    open_trace=open_trace||pinnacle_active.load();
    if(!autonomous_mechanisms_qualified&&!pinnacle_active.load()){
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

        if(errno||ma<0){
            if(open_trace){if(capture)std::printf("DRIVE CURRENT INVALID port=%d; telemetry only\n",port);continue;}
            reason="motor current read";return false;
        }
        if(!open_trace&&ma>2000){
            reason="motor current";
            return false;
        }
        if(open_trace){
            const unsigned now=pros::millis();
            const bool high=ma>2000;
            if(capture){
                errno=0;
                const auto limit=pros::c::motor_get_current_limit(port);
                if(errno||limit<=0||limit>2500){
                    std::printf("DRIVE CURRENT LIMIT INVALID port=%d limit_ma=%ld\n",port,(long)limit);
                    // Read-only diagnostic; never change the native firmware current limit.
                }
                std::printf("DRIVE NATIVE CURRENT port=%d limit_ma=%ld draw_ma=%ld\n",port,(long)limit,(long)ma);
                last_drive_current_log[port]=now;
            }
            if(!capture&&high&&(!drive_current_warning[port]||now-last_drive_current_log[port]>=250u)){
                std::printf("DRIVE CURRENT WARNING port=%d ma=%ld; native limit retained\n",port,(long)ma);
                last_drive_current_log[port]=now;
            }
            drive_current_warning[port]=high;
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
                if((mode==Owner::lift_test||pinnacle_active.load()) && (!auton_mode()||!emergency_clear()||
                    pros::millis()-lift_test_beat.load()>100u||
                    pros::millis()-lift_test_started.load()>=(pinnacle_active.load()?pinnacle_deadline_ms:lift_test_deadline_ms))){
                    revoke("lift/pinnacle watchdog/mode/A",true);
                    if(mode==Owner::autonomous)chassis.cancelAllMotions();
                }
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
// Lift-only V7 or bounded unloaded Pinnacle approach. Shared V7 lift loop.
// Combined mode owns drivetrain and claw only for the recorded scoring approach.
// No toggle commands, no competition mechanism qualification asserted.
static void run_lift_timing_test_impl(const PinnacleRoute* selected_route){
    using namespace mechanisms;
    const bool combined = selected_route != nullptr;
    const PinnacleRoute route = combined ? *selected_route : PinnacleRoute{};
    // Reject invalid edits before acquiring ownership or commanding hardware.
    const auto valid_speed_timeout = [](float speed, int timeout){
        return std::isfinite(speed) && speed >= 1 && speed <= 127 && timeout > 0 && timeout <= 15000;
    };
    const auto valid_point = [&](const PinnaclePoint& q){
        return std::isfinite(q.x) && std::isfinite(q.y) && valid_speed_timeout(q.max_speed,q.timeout_ms);
    };
    const auto valid_turn = [&](const PinnacleTurn& q){
        return std::isfinite(q.heading) && valid_speed_timeout(q.max_speed,q.timeout_ms);
    };
    if(combined && (!valid_point(route.clearance_drive) || !valid_turn(route.initial_turn) ||
       !valid_point(route.transit_drive) || !valid_turn(route.lift_alignment) ||
       !valid_turn(route.goal_alignment) || !valid_point(route.scoring_drive) ||
       !std::isfinite(route.lift_clearance_deg) || route.lift_clearance_deg <= 0 ||
       route.lift_clearance_deg > 396.0)){
        std::printf("PINNACLE BLOCK: invalid route parameters in src/autons.cpp\n");
        return;
    }
    const double clearance=combined?route.lift_clearance_deg:287.84, score=combined?0.0:80.77;
    const double upper_guard=combined?400.0:340.0; // bounded test envelope, NOT a full travel limit
    int cap_mv=6000; // reduced-voltage limit if P14 has the known baseline flag
    constexpr double diagnostic_tolerance_deg=4.0;
    constexpr double ki_mv_per_deg_s=500.0, integral_cap_mv=3500.0;
    constexpr unsigned move_timeout=4000, hold_ms=1000;
    // Fault 4 is a reported overcurrent bit, not a measured current threshold.
    // Permit isolated reports; retain independent electrical and motion guards.
    bool p14_baseline_driver_fault=false;
    unsigned last_bits[22]{};
    bool high_current[22]{};
    unsigned high_since[22]{};
    auto healthy_lift=[&](bool capture=false){
        if(!mechanism_hw.healthy()){
            std::printf("LIFT HEALTH: device/config mismatch\n");return false;
        }
        for(int port:{13,14,15}){
            errno=0;const auto bits=pros::c::motor_get_faults(port);
            if(errno){std::printf("LIFT HEALTH: communication port=%d\n",port);return false;}
            if(capture && port==14 && (bits&2u)!=0u && (bits&~6u)==0u){
                p14_baseline_driver_fault=true;
                std::printf("LIFT WARNING: baseline P14 H-bridge flag; 6000 mV cap\n");
            }
            if(port==14 && (bits&2u)==0u && p14_baseline_driver_fault){
                p14_baseline_driver_fault=false;
                std::printf("LIFT HEALTH: P14 baseline flag cleared\n");
            }
            const unsigned allowed=4u|((port==14&&p14_baseline_driver_fault)?2u:0u);
            if((bits&~allowed)!=0u){
                std::printf("LIFT HEALTH: blocking fault port=%d faults=%lu\n",port,(unsigned long)bits);return false;
            }
            errno=0;const auto t=pros::c::motor_get_temperature(port);
            if(errno||!std::isfinite(t)||t<0||t>=50){
                std::printf("LIFT HEALTH: temperature port=%d value=%.2f\n",port,t);return false;
            }
            errno=0;const auto ma=pros::c::motor_get_current_draw(port);
            if(errno||ma<0||ma>2500){
                std::printf("LIFT HEALTH: current port=%d value=%ld\n",port,(long)ma);return false;
            }
            if(capture||last_bits[port]!=bits){
                std::printf("LIFT MOTOR port=%d faults=%lu current_ma=%ld temp_c=%.1f\n",port,(unsigned long)bits,(long)ma,t);
                last_bits[port]=bits;
            }
            const unsigned now=pros::millis();
            if(ma>2000){
                if(!high_current[port]){high_current[port]=true;high_since[port]=now;}
                if(now-high_since[port]>=200u){
                    std::printf("LIFT %s: sustained current port=%d value=%ld\n",combined?"WARNING":"HEALTH",port,(long)ma);
                    if(!combined)return false;
                    high_since[port]=now;
                }
            }else high_current[port]=false;
        }
        return true;
    };
    if(combined)std::printf("PINNACLE V8 READABLE ROUTE (UNCHANGED DEFAULTS): EMPTY OPEN FIELD ONLY, no goal or preload; final heading warning only; lower to 0.00 then open claw; position and lift checks; A/disable stops.\n");
    else std::printf("LIFT TEST V7: AUTO START. OVERCURRENT FLAG LOGGED; MEASURED CURRENT GUARDED. No Y. Empty lift, home, clear 0..340 P16 deg. Disable or A to abort. No drive/claw.\n");
    std::fflush(stdout);
    LiftControl test(diagnostic_tolerance_deg);
    unsigned started=0,phase_started=0;
    bool velocity_mode=false;
    bool lift_enabled=true;
    {
        Lock transition(transition_mutex);
        if(!ready||faulted||!auton_mode()||!emergency_clear()){std::printf("LIFT TEST BLOCK: mode or fault\n");return;}
        revoke("lift test transition",false);drain_native();
        bool zero_ok=false;{Lock output(output_mutex);zero_ok=raw_zero();}
        if(!zero_ok){std::printf("LIFT TEST BLOCK: drive zero failed\n");return;}
        Lock lock(mechanism_mutex);
        const double p=mechanism_hw.lift_position();
        started=phase_started=pros::millis();
        if(!healthy_lift(true)){
            std::printf("LIFT TEST BLOCK: health\n");return;
        }
        cap_mv=(combined||p14_baseline_driver_fault)?6000:config::voltage_cap;
        velocity_mode=!combined&&!p14_baseline_driver_fault;
        if(combined&&(!sensors_healthy()||!native_health(true,true))){std::printf("PINNACLE BLOCK: drive health\n");return;}
        if(lift_enabled&&!test.establish_home(p,started)){
            std::printf("LIFT TEST BLOCK: home p=%.2f\n",p);return;
        }
        if(combined&&!mechanism_controller.pinnacle_claw(false)){
            std::printf("PINNACLE BLOCK: close rejected\n");return;
        }
        if(lift_enabled&&!test.target(combined?0.0:clearance,move_timeout,Finish::hold,true,p,started)){
            std::printf("LIFT TEST BLOCK: target p=%.2f\n",p);return;
        }
        lift_test_started=started;lift_test_beat=started;
        {Lock output(output_mutex);low_power=false;pinnacle_active=combined;owner=combined?Owner::autonomous:Owner::lift_test;reason=combined?"pinnacle running":"lift test running";}
    }
    enum class Phase{raise=0,hold=1,lower=2,final_hold=3,straight=4,turn=5,curve=8,final_arc=9,align_raise=10,raise_wait=11,align_goal=12};Phase phase=combined?Phase::straight:Phase::raise;
    // Same target data for motion commands AND arrival gates; edit src/autons.cpp only.
    const float sx=route.clearance_drive.x,sy=route.clearance_drive.y,turn_h=route.initial_turn.heading;
    const float bx=route.transit_drive.x,by=route.transit_drive.y,bh=route.lift_alignment.heading;
    const float gx=route.scoring_drive.x,gy=route.scoring_drive.y,gh=route.goal_alignment.heading;
    constexpr double position_tol=1.0,heading_tol=4.0; // final scoring only
    constexpr double transit_position_tol=2.0,transit_heading_tol=8.0; // unloaded commissioning trial
    unsigned drive_started=started,drive_timeout=2500;
    const auto arrived=[&](float x,float y,float h,bool position,bool heading,bool transit=false){
        const auto q=chassis.getPose();
        return std::isfinite(q.x)&&std::isfinite(q.y)&&std::isfinite(q.theta)&&
            (!position||std::hypot(q.x-x,q.y-y)<=(transit?transit_position_tol:position_tol))&&
            (!heading||std::abs(std::remainder(double(q.theta-h),360.0))<=(transit?transit_heading_tol:heading_tol));
    };
    unsigned route_warnings=0;
    const auto start_drive=[&](Phase next){
        if(!autonomous_allowed()||!pinnacle_active.load())return false;
        phase=next;drive_started=pros::millis();
        switch(next){
        case Phase::straight:drive_timeout=route.clearance_drive.timeout_ms;chassis.moveToPoint(sx,sy,drive_timeout,{.maxSpeed=route.clearance_drive.max_speed});break;
        case Phase::turn:drive_timeout=route.initial_turn.timeout_ms;chassis.turnToHeading(turn_h,drive_timeout,{.maxSpeed=route.initial_turn.max_speed});break;
        case Phase::curve:drive_timeout=route.transit_drive.timeout_ms;chassis.moveToPoint(bx,by,drive_timeout,{.maxSpeed=route.transit_drive.max_speed});break;
        case Phase::align_raise:drive_timeout=route.lift_alignment.timeout_ms;chassis.turnToHeading(bh,drive_timeout,{.maxSpeed=route.lift_alignment.max_speed});break;
        case Phase::align_goal:drive_timeout=route.goal_alignment.timeout_ms;chassis.turnToHeading(gh,drive_timeout,{.maxSpeed=route.goal_alignment.max_speed});break;
        case Phase::final_arc:drive_timeout=route.scoring_drive.timeout_ms;chassis.moveToPoint(gx,gy,drive_timeout,{.maxSpeed=route.scoring_drive.max_speed});break;
        default:return false;
        }
        std::printf("PINNACLE STAGE %d ms=%u\n",(int)next,(unsigned)(pros::millis()-started));return true;
    };
    unsigned hold_start=0,last_log=started-50,last_feedback_log=started-200,first_band=0;bool band_seen=false;
    double peak=0,minimum=clearance,hold_min=clearance,hold_max=clearance;
    const char* failure=nullptr;bool complete=false;
    double integral_mv=0.0, previous_error=0.0;
    unsigned previous_update=started;
    std::printf("LIFT TEST START clearance=%.2f score=%.2f cap_mv=%d kp=%.2f ki=%.2f tolerance=%.2f settle_ms=%u\n",clearance,score,cap_mv,config::kp,ki_mv_per_deg_s,diagnostic_tolerance_deg,(unsigned)config::settle_ms);
    std::printf("LIFT CONTROL mode=%s\n",velocity_mode?"driver velocity":"reduced voltage PI");
    if(combined){chassis.setPose(0,0,0);if(!start_drive(Phase::straight))failure="initial drive rejected";}
    while(!failure&&!complete){
        const auto now=pros::millis(); double p=0;LiftStatus st{};int mv=0;int rpm=0;
        {
            Lock transition(transition_mutex);
            if(owner!=(combined?Owner::autonomous:Owner::lift_test)||faulted||!auton_mode()||!emergency_clear()||now-started>=(combined?pinnacle_deadline_ms:lift_test_deadline_ms)){failure="owner/mode/A/deadline";}
            else {
                Lock lock(mechanism_mutex);
                p=mechanism_hw.lift_position();
                if(!lift_enabled) { if(!mechanism_hw.write_lift({}))failure="lift stop write"; }
                else if(!std::isfinite(p)||p < -config::tolerance_deg||p>upper_guard||!healthy_lift())failure="lift health or travel envelope";
                else {
                    auto out=test.update(p,now);st=test.status();
                    if(st.result!=LiftResult::running&&st.result!=LiftResult::reached)failure="lift controller fault/timeout/limit";
                    else if(out.velocity)failure="unexpected velocity command";
                    else if(velocity_mode){
                        const double error=st.target-p;
                        if(std::abs(error)>diagnostic_tolerance_deg){
                            const int limit=error>0?config::up_rpm:config::down_rpm;
                            const int magnitude=static_cast<int>(std::clamp(2.5*std::abs(error),20.0,double(limit)));
                            rpm=error>0?magnitude:-magnitude;
                        }
                        if(!auton_mode()||!emergency_clear()||!mechanism_hw.write_lift({rpm!=0,rpm}))failure="lift write/mode/A";
                    }else {
                        // Diagnostic-only integral compensation for the observed steady-state stall.
                        // Reset on target transition, reversal or entry into tolerance.
                        const double error=st.target-p;
                        const double dt=std::min<unsigned long>(now-previous_update,50UL)*0.001;
                        previous_update=now;
                        if(std::abs(error)<=diagnostic_tolerance_deg || error*previous_error<0.0) integral_mv=0.0;
                        if(std::abs(error)>diagnostic_tolerance_deg){
                            const double proposed=std::clamp(integral_mv+ki_mv_per_deg_s*error*dt,-integral_cap_mv,integral_cap_mv);
                            const double command=out.value+proposed;
                            if(std::abs(command)<=cap_mv || command*error<0.0) integral_mv=proposed;
                        }
                        previous_error=error;
                        mv=static_cast<int>(std::clamp(out.value+integral_mv,-double(cap_mv),double(cap_mv)));
                        // Home approach only: slow the final descent and never drive down at the lower stop.
                        if(combined && st.target==0.0 && p<=40.0 && mv<0){
                            mv=std::max(mv,-1500);
                            if(p<=config::lower_stop_deg){mv=0;integral_mv=0.0;}
                        }
                        if(!auton_mode()||!emergency_clear()||!mechanism_hw.write_lift({false,mv}))failure="lift write/mode/A";
                    }
                }
                if(failure){
                    if(!mechanism_hw.write_lift({}))failure="lift stop write";
                }
            }
            if(!failure)lift_test_beat=pros::millis();
        }
        if(failure)break;
        if(now-last_log>=50u){last_log=now;if(combined){const auto q=chassis.getPose();std::printf("PINNACLE POSE ms=%u stage=%d x=%.3f y=%.3f h=%.2f lift=%.2f target=%.2f settled=%d mv=%d drive_l=%d drive_r=%d\n",(unsigned)(now-started),(int)phase,q.x,q.y,q.theta,p,st.target,(int)st.settled,mv,left_command.load(),right_command.load());}else std::printf("LIFT SAMPLE ms=%u phase=%d target=%.2f pos=%.2f mv=%d rpm=%d i_mv=%.1f settled=%d\n",(unsigned)(now-started),(int)phase,st.target,p,mv,rpm,integral_mv,(int)st.settled);}
        if(combined){
            const bool driving=phase==Phase::straight||phase==Phase::turn||phase==Phase::curve||phase==Phase::final_arc||phase==Phase::align_raise||phase==Phase::align_goal;
            if(driving&&now-last_feedback_log>=200u){
                last_feedback_log=now;
                const auto v7=hw::vertical.get_position();
                const auto v5=hw::horizontal.get_position();
                const double l6=hw::left.get_actual_velocity(0),l4=hw::left.get_actual_velocity(1);
                const double r3=hw::right.get_actual_velocity(0),r2=hw::right.get_actual_velocity(1);
                std::printf("PINNACLE FEEDBACK ms=%u stage=%d p7_cdeg=%ld p5_cdeg=%ld rpm6=%.1f rpm4=%.1f rpm3=%.1f rpm2=%.1f\n",(unsigned)(now-started),(int)phase,(long)v7,(long)v5,l6,l4,r3,r2);
            }
            // Stop rather than advancing after an unqualified movement or lift fault.
            if(driving){
                if((phase==Phase::align_goal||phase==Phase::final_arc)&&p<clearance-8.0){failure="clearance lost";break;}
                if(now-drive_started>drive_timeout+150u&&chassis.isInMotion()){
                    chassis.cancelAllMotions();failure="native drive watchdog";
                }
                if(!failure&&now-drive_started>=100u&&!chassis.isInMotion()){
                    const auto q=chassis.getPose();
                    std::printf("PINNACLE DRIVE EXIT stage=%d elapsed_ms=%u x=%.3f y=%.3f h=%.2f\n",(int)phase,(unsigned)(now-drive_started),q.x,q.y,q.theta);
                    switch(phase){
                    case Phase::straight:
                        if(!arrived(sx,sy,0,true,false,true))failure="straight pose";
                        else if(!start_drive(Phase::turn))failure="turn rejected";
                        break;
                    case Phase::turn:
                        if(!arrived(sx,sy,turn_h,false,true,true))failure="initial heading";
                        else if(!start_drive(Phase::curve))failure="transit rejected";
                        break;
                    case Phase::curve:
                        if(!arrived(bx,by,bh,true,false,true))failure="transit pose";
                        else if(!start_drive(Phase::align_raise))failure="raise alignment rejected";
                        break;
                    case Phase::align_raise:
                        if(!arrived(bx,by,bh,true,true,true))failure="raise pose";
                        else if(!test.target(clearance,move_timeout,Finish::hold,true,p,now))failure="raise rejected";
                        else{phase=Phase::raise_wait;phase_started=now;integral_mv=0;previous_error=0;previous_update=now;std::printf("PINNACLE RAISE\n");}
                        break;
                    case Phase::align_goal:
                        if(!arrived(bx,by,gh,true,true,true)||!st.settled||std::abs(p-clearance)>diagnostic_tolerance_deg)failure="approach alignment or clearance";
                        else if(!start_drive(Phase::final_arc))failure="final approach rejected";
                        break;
                    case Phase::final_arc:
                        if(!arrived(gx,gy,gh,true,false,false))failure="final position";
                        else if(!arrived(gx,gy,gh,false,true,false)){
                            ++route_warnings;
                            std::printf("PINNACLE WARNING final heading error=%.2f; continuing unloaded lift test\n",std::abs(std::remainder(double(q.theta-gh),360.0)));
                        }
                        if(failure)break;
                        if(!test.target(score,move_timeout,Finish::hold,true,p,now))failure="lower target rejected";
                        else{phase=Phase::lower;phase_started=now;integral_mv=0;previous_error=0;previous_update=now;minimum=p;std::printf("PINNACLE LOWER to 0.00; open claw after settle\n");}
                        break;
                    default:break;
                    }
                }
            }else if(phase==Phase::raise_wait){
                if(st.settled&&st.result==LiftResult::reached&&std::abs(p-clearance)<=diagnostic_tolerance_deg){
                    if(!start_drive(Phase::align_goal))failure="goal alignment rejected";
                }
            }else if(phase==Phase::lower){
                minimum=std::min(minimum,p);
                if(st.settled&&st.result==LiftResult::reached){
                    std::printf("PINNACLE LOWER READY ms=%u p=%.2f minimum=%.2f; awaiting claw release\n",(unsigned)(now-phase_started),p,minimum);
                    phase=Phase::final_hold;hold_start=now;
                }
            }else if(phase==Phase::final_hold){
                if(now-hold_start>=200u){
                    if(!st.settled)failure="lower hold drift";
                    else {
                        Lock transition(transition_mutex);
                        Lock lock(mechanism_mutex);
                        const double release_p=mechanism_hw.lift_position();
                        if(!autonomous_allowed()||!pinnacle_active.load()||!emergency_clear()||
                           pros::millis()-started>=pinnacle_deadline_ms)failure="final claw mode/A/deadline";
                        else if(!std::isfinite(release_p)||std::abs(release_p-score)>diagnostic_tolerance_deg||
                                chassis.isInMotion()||!arrived(gx,gy,gh,true,false,false))failure="final position or lift drift";
                        else if(!mechanism_controller.pinnacle_claw(true))failure="claw open rejected";
                        else {
                            std::printf("PINNACLE CLAW OPEN ms=%u lift=%.2f\n",(unsigned)(pros::millis()-started),release_p);
                            complete=true;
                        }
                    }
                }
            }
        }else if(phase==Phase::raise||phase==Phase::lower){
            if(!band_seen&&std::abs(p-st.target)<=diagnostic_tolerance_deg){first_band=now-phase_started;band_seen=true;}
            if(phase==Phase::raise)peak=std::max(peak,p);else minimum=std::min(minimum,p);
            if(st.settled&&st.result==LiftResult::reached){
                std::printf("LIFT RESULT %s first_band_ms=%u settled_ms=%u pos=%.2f error=%.2f extreme=%.2f\n",phase==Phase::raise?"RAISE":"LOWER",first_band,(unsigned)(now-phase_started),p,st.target-p,phase==Phase::raise?peak:minimum);
                hold_start=now;
                if(phase==Phase::raise){phase=Phase::hold;hold_min=hold_max=p;}
                else phase=Phase::final_hold;
            }
        }else if(phase==Phase::hold){
            hold_min=std::min(hold_min,p);hold_max=std::max(hold_max,p);
            if(now-hold_start>=hold_ms){
                std::printf("LIFT HOLD min=%.2f max=%.2f settled=%d\n",hold_min,hold_max,(int)st.settled);
                if(!st.settled||hold_min<clearance-5||hold_max>clearance+5){failure="hold drift";}
                else if(!test.target(score,move_timeout,Finish::hold,true,p,now))failure="lower target rejected";
                else{phase=Phase::lower;phase_started=now;band_seen=false;first_band=0;minimum=p;integral_mv=0.0;previous_error=0.0;previous_update=now;}
            }
        }else if(now-hold_start>=500u){if(!st.settled)failure="final hold drift";else complete=true;}
        pros::delay(10);
    }
    {
        Lock transition(transition_mutex);
        bool stopped=false;{Lock lock(mechanism_mutex);stopped=mechanism_hw.write_lift({});}
        if(!stopped){failure="lift stop write";complete=false;}
        if(combined&&failure){
            std::printf("PINNACLE STOP DETAIL stage=%d route_reason=%s runtime_reason=%s elapsed_ms=%u\n",(int)phase,failure,reason.load(),(unsigned)(pros::millis()-started));
        }
        revoke(failure?failure:combined?"pinnacle approach complete":"lift test complete",failure!=nullptr);
        if(combined)drain_native();
    }
    if(combined)std::printf("PINNACLE TRACE %s warnings=%u lift_available=%d reason=%s (not scoring qualification)\n",complete&&!failure?"COMPLETE":"STOPPED",route_warnings,(int)lift_enabled,failure?failure:"complete");
    else std::printf("LIFT TEST %s reason=%s\n",complete&&!failure?"PASS":"FAIL",failure?failure:"complete");
    std::fflush(stdout);
}
void run_lift_timing_test(){run_lift_timing_test_impl(nullptr);}
void run_pinnacle(const PinnacleRoute& route){run_lift_timing_test_impl(&route);}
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
