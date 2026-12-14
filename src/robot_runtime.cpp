#include "quiet_match.hpp"
#include "simple_auton.hpp"
#include "practice_final_approach.hpp"
#include "practice_rolling_approach.hpp"
#include "fast_preload_path.hpp"
#include "practice_continuity.hpp"
#include "motor_health.hpp"
#include "current_transient.hpp"
#include "recorder_access.hpp"
#include "continuity.hpp"
#include "rapid_calibration.hpp"
#include "telemetry_queue.hpp"
#include "robot_runtime.hpp"
#include "optical_toggle.hpp"
#include "pinnacle_config.hpp"
#include "powered_test_menu.hpp"
#include "pinnacle_logger.hpp"
#include "native_stationarity.hpp"
#include "auton_commands.hpp"
#include "recorded_preload.hpp"
#include "transit_policy.hpp"
#include "v8_lift_service.hpp"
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
#include <cstring>
#include <unistd.h>
namespace autons { bool pinnacle_optimization_mode(); bool school_preload_mode(); }
namespace {
enum class Owner{none,driver,autonomous,lift_test};
std::atomic<Owner> owner{Owner::none};
std::atomic<bool> ready{false},faulted{false},low_power{false};
std::atomic<bool> odom_ready{false},odom_started{false},mechanisms_ready{false},drive_feedback_ready{false};
// Retain the first localization failure across later entry attempts. A successful
// read alone cannot certify the integrated pose after localization was lost.
std::atomic<const char*> odom_failure{"not initialized"};
std::atomic<int> odom_failure_port{0};
std::atomic<unsigned> driver_beat{0},low_power_started{0};
std::atomic<unsigned> lift_test_beat{0},lift_test_started{0};
std::atomic<bool> pinnacle_active{false}, school_preload_active{false};
// The overlap bench test uses ordinary current checks, not Pinnacle trace exceptions.
std::atomic<bool> overlap_diagnostic{false};
std::atomic<bool> pinnacle_field_session{false};
constexpr unsigned pinnacle_deadline_ms=15000;
constexpr unsigned recorded_skills_deadline_ms=60000;
std::atomic<unsigned> active_pinnacle_deadline_ms{pinnacle_deadline_ms};
constexpr unsigned lift_test_deadline_ms=12000;
std::atomic<int> left_command{0},right_command{0};
std::atomic<const char*> reason{"not initialized"};
pros::Mutex output_mutex,mechanism_mutex,transition_mutex;
// Driver brake-mode write cache. Protected by output_mutex; every stop and
// native autonomous brake-mode write invalidates it. Never caches motor writes.
bool driver_brake_known=false;
pros::MotorBrake driver_brake_mode=pros::MotorBrake::brake;
robot::mechanisms::ProsHardware mechanism_hw(hw::lift_top,hw::lift_left,hw::lift_right,hw::lift_rotation,hw::toggle);
robot::mechanisms::Mechanisms mechanism_controller(mechanism_hw);
bool driver_mechanism_session=false,auton_mechanism_session=false;
bool isolated_toggle_authorized=false,isolated_toggle_failed=false;
bool driver_mechanism_retryable=false;
std::atomic<bool> stationary_mechanism_active{false};
// Recorder only: last accepted logical driver Toggle command; 999 = unknown.
// Called under mechanism_mutex. Does not issue or alter motor commands.
std::atomic<int> recorded_toggle_command{0};
void record_toggle_command(int command){
    if(recorded_toggle_command.exchange(command)!=command){
        telemetry::printf("ROUTE TOGGLE clock_ms=%u cmd=%d\n",(unsigned)pros::millis(),command);
    }
}
// Leave combined autonomous mechanisms unqualified until on-site acceptance.
constexpr bool autonomous_mechanisms_qualified=false;
using Lock=robot::continuity::Guard<pros::Mutex>;
std::atomic<bool> stop_pending{false};
std::atomic<bool> driver_read_hold{false};
void lock_timeout(const char* mutex){
 const auto id=std::strcmp(mutex,"output_mutex")==0?robot::continuity::Code::lock_output:std::strcmp(mutex,"mechanism_mutex")==0?robot::continuity::Code::lock_mechanism:robot::continuity::Code::lock_transition;
 robot::continuity::ledger.note(id,pros::millis(),robot::continuity::Effect::global);
 owner=Owner::none;faulted=true;stop_pending=true;stationary_mechanism_active=false;reason="control lock timeout";
}
bool driver_mode(){return !pros::competition::is_disabled()&&!pros::competition::is_autonomous()&&
    (!robot::pinnacle::config::calibration_only||!pros::competition::is_connected());}
// Standalone calibration only. Never emulate autonomous on field control.
std::atomic<bool> standalone_calibration{false};
bool standalone_driver_mode(){return !pros::competition::is_connected() && driver_mode();}
// Observer permission only; never used by motor writers or ownership acquisition.
bool passive_recorder_allowed(){return robot::recording::passive_allowed(
    robot::pinnacle::config::calibration_only,pros::competition::is_connected(),
    pros::competition::is_autonomous(),owner.load()==Owner::none,odom_ready.load());}
bool recorder_menu_allowed(){return passive_recorder_allowed()||
    (standalone_driver_mode()&&owner.load()==Owner::driver&&!faulted.load());}
robot::test_menu::Mode powered_test_mode(){return {pros::competition::is_connected()!=0,pros::competition::is_competition_switch()!=0,
    pros::competition::is_field_control()!=0,pros::competition::is_autonomous()!=0,pros::competition::is_disabled()!=0};}
bool auton_mode(){
    if(robot::competition::active())return robot::competition::allowed(pros::millis());
    if constexpr(robot::test_menu::enabled)return robot::test_menu::mayRun(powered_test_mode())&&!standalone_calibration.load();
    if(standalone_calibration.load())return standalone_driver_mode();
    return !pros::competition::is_disabled()&&pros::competition::is_autonomous();
}
bool overlap_mode_ok(){
    // The school competition session has its own reviewed real-mode policy.
    // Legacy practice and unrelated Pinnacle plans keep their original gates.
    if(robot::competition::active())return robot::competition::allowed(pros::millis());
    return !standalone_calibration.load() &&
           !pros::competition::is_field_control() &&
           pros::competition::is_autonomous() &&
           !pros::competition::is_disabled();
}
bool pinnacle_field_mode_ok(){
    return !standalone_calibration.load()&&robot::pinnacle::authorizedMode(robot::pinnacle::NativeAuthorization::field,
        false,robot::pinnacle::config::select_preload_fallback?robot::pinnacle::config::preload_competition_qualified:robot::pinnacle::config::field_autonomous_qualified,
        {pros::competition::is_connected()!=0,pros::competition::is_competition_switch()!=0,pros::competition::is_field_control()!=0,pros::competition::is_autonomous()!=0,pros::competition::is_disabled()!=0});
}
bool strict_session_mode_ok(){return pinnacle_field_session.load()?pinnacle_field_mode_ok():overlap_mode_ok();}
bool low_power_expired(){return low_power.load()&&pros::millis()-low_power_started.load()>=4000u;}
bool emergency_clear(){errno=0;const int c=hw::controller.is_connected();if(errno||(c!=1&&c!=2))return false;errno=0;const int a=hw::controller.get_digital(pros::E_CONTROLLER_DIGITAL_A);return !errno&&a==0;}
template<class F> bool checked_write(F f){errno=0;const auto rc=f();return rc==1&&!errno;}
template<class F> bool checked_stop_write(F f){for(unsigned i=0;i<3;++i)if(checked_write(f))return true;return false;}
bool raw_zero(){
    driver_brake_known=false; // all transitions retain verified zero and BRAKE writes
    const bool l=checked_stop_write([]{return hw::left.pros::MotorGroup::move_voltage(0);});
    const bool r=checked_stop_write([]{return hw::right.pros::MotorGroup::move_voltage(0);});
    robot::motor_health::command(6,0,1,pros::millis(),l);robot::motor_health::command(4,0,1,pros::millis(),l);robot::motor_health::command(3,0,1,pros::millis(),r);robot::motor_health::command(2,0,1,pros::millis(),r);
    left_command=right_command=0;
    const bool lb=checked_stop_write([]{return hw::left.pros::MotorGroup::set_brake_mode_all(pros::MotorBrake::brake);});
    const bool rb=checked_stop_write([]{return hw::right.pros::MotorGroup::set_brake_mode_all(pros::MotorBrake::brake);});
    const bool stopped=l&&r&&lb&&rb;
    if(!stopped){owner=Owner::none;faulted=true;stop_pending=true;reason="zero unconfirmed";robot::continuity::ledger.note(robot::continuity::Code::zero_unconfirmed,pros::millis(),robot::continuity::Effect::global);}
    return stopped;
}
void revoke(const char* why,bool latch){
    stationary_mechanism_active=false;
    driver_read_hold=false; // a driver-only pause never crosses an ownership/mode transition
    owner=Owner::none; // revoke authority before any potentially contended stop acquisition
    const auto id=std::strcmp(why,"driver heartbeat")==0?robot::continuity::Code::heartbeat:std::strcmp(why,"disabled")==0||std::strcmp(why,"competition mode")==0?robot::continuity::Code::mode:robot::continuity::Code::safety;
    robot::continuity::ledger.note(id,pros::millis(),latch?robot::continuity::Effect::global:robot::continuity::Effect::milestone);
    {Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return;}owner=Owner::none;pinnacle_active=false;school_preload_active=false;overlap_diagnostic=false;pinnacle_field_session=false;active_pinnacle_deadline_ms=pinnacle_deadline_ms;const bool stopped=raw_zero();if(stopped)reason=why;if(latch||!stopped)faulted=true;if(!stopped)telemetry::printf("STOP WARNING: drivetrain zero/brake acknowledgement failed; outputs revoked\n");}
    robot::stop_mechanisms();
}
unsigned baseline_faults[22]{};
// Trace mode uses native current regulation; ordinary modes distinguish
// transient current from a sustained near-zero-speed load condition.
unsigned last_drive_current_log[22]{};
bool drive_current_warning[22]{};
robot::motor_health::CurrentTransient drive_current_guard[22]{};
bool native_health(bool capture=false,bool open_trace=false,bool driver_only=false){
    const bool overlap=overlap_diagnostic.load();
    if(overlap&&!strict_session_mode_ok()){reason="overlap field connected";return false;}
    open_trace=!overlap&&!school_preload_active.load()&&(open_trace||pinnacle_active.load());
    if(!driver_only&&!autonomous_mechanisms_qualified&&!pinnacle_active.load()){
        const double lift=mechanism_hw.lift_position();

        if(!std::isfinite(lift)||(owner!=Owner::autonomous&&std::abs(lift)>3.0)){
            telemetry::printf("LIFT HOME FAIL port=16 lift_deg=%.3f finite=%d limit_deg=3.0\n",lift,static_cast<int>(std::isfinite(lift)));
            reason="lift not at home";
            return false;
        }
    }

    for(int port:{6,4,3,2}){
        errno=0;
        auto type=pros::c::get_plugged_type(static_cast<std::uint8_t>(port));
        if(errno){errno=0;type=pros::c::get_plugged_type(static_cast<std::uint8_t>(port));}
        if(errno||type!=pros::c::E_DEVICE_MOTOR){
            reason="motor communication";robot::continuity::ledger.note(robot::continuity::Code::drive_read,pros::millis(),robot::continuity::Effect::global,port);return false;
        }
        errno=0;
        const auto raw_bits=pros::c::motor_get_faults(port);
        const bool fault_valid=!errno&&raw_bits!=unsigned(PROS_ERR);
        robot::motor_health::danger(port,raw_bits,fault_valid);
        const auto bits=fault_valid?raw_bits:baseline_faults[port];
        // Optional fault-report read failures do not override verified connection
        // and temperature. Never clear a previously reported blocking condition
        // on the basis of an unreadable sample. Native firmware is unchanged.
        errno=0;
        double t=pros::c::motor_get_temperature(port);
        if(errno||!std::isfinite(t)||t<0){errno=0;t=pros::c::motor_get_temperature(port);}
        if(errno||!std::isfinite(t)||t<0){
            telemetry::printf("DRIVE TEMPERATURE INVALID port=%d value=%.2f faults=%lu\n",port,t,(unsigned long)bits);
            reason="motor temperature read";robot::continuity::ledger.note(robot::continuity::Code::drive_read,pros::millis(),robot::continuity::Effect::global,port);
            return false;
        }
        constexpr double warm_c=50.0, stop_c=65.0;
        const bool warm=t>=warm_c;
        if(robot::motor_health::active(port)){
            telemetry::printf("MOTOR PROTECTIVE FAULT port=%d faults=%lu temp_c=%.2f\n",port,(unsigned long)bits,t);
            reason="motor protective fault";robot::continuity::ledger.note(robot::continuity::Code::drive_electrical,pros::millis(),robot::continuity::Effect::global,port);
            return false;
        }
        if(t>=stop_c||(!driver_only&&low_power.load()&&warm)){
            telemetry::printf("DRIVE THERMAL STOP port=%d temp_c=%.2f faults=%lu\n",port,t,(unsigned long)bits);
            reason="motor temperature";robot::continuity::ledger.note(robot::continuity::Code::drive_temperature,pros::millis(),robot::continuity::Effect::global,port);
            return false;
        }
        static bool drive_warm[22]{};
        static unsigned driver_fault_log_at[22]{};
        const unsigned diagnostic_now=pros::millis();
        const bool changed=baseline_faults[port]!=bits;
        const bool warm_changed=drive_warm[port]!=warm;
        const bool report=capture||warm_changed||(changed&&(!driver_only||diagnostic_now-driver_fault_log_at[port]>=1000u));
        if(report){
            if(driver_only)driver_fault_log_at[port]=diagnostic_now;
            telemetry::printf("DRIVE THERMAL port=%d temp_c=%.2f faults=%lu policy=%s\n",
                        port,t,(unsigned long)bits,warm?"warm; native protection retained":"normal");
        }
        if((bits&2u)&&report)telemetry::printf("HB REPORT port=%d faults=%lu; native protection retained\n",port,(unsigned long)bits);
        baseline_faults[port]=bits;
        drive_warm[port]=warm;

        errno=0;
        const auto ma=pros::c::motor_get_current_draw(port);

        const bool current_valid=!errno&&ma>=0&&ma!=PROS_ERR;
        const unsigned current_now=pros::millis();
        const bool conservative=!driver_only&&low_power.load();
        // Current alone is not a fault. Read speed only on high-current samples.
        // A genuine sustained stalled/high-current motor still requires a stop.
        double rpm=0;bool rpm_valid=false;
        if(current_valid&&ma>robot::motor_health::CurrentTransient::limit_ma&&!open_trace&&!conservative){
            errno=0;rpm=pros::c::motor_get_actual_velocity(port);rpm_valid=!errno&&std::isfinite(rpm);
        }
        const bool sustained=drive_current_guard[port].stop(ma,current_valid&&!open_trace&&!conservative,rpm,rpm_valid,current_now);
        if(!current_valid){
            if(capture)telemetry::printf("DRIVE CURRENT INVALID port=%d; telemetry only\n",port);
            continue;
        }
        // Preserve the low-power qualification cutoff. Ordinary drive uses a
        // sustained stall guard rather than stopping on a current sample alone.
        const bool normal_monitor=!open_trace&&(driver_only||!low_power.load());
        if(!open_trace){
            if(conservative?ma>2000:sustained){
                telemetry::printf(
                    "DRIVE CURRENT STOP port=%d ma=%ld cutoff=%d policy=%s faults=%lu temp_c=%.2f\n",
                    port,(long)ma,conservative?2000:2500,conservative?"low-power":"confirmed sustained high-current stall",
                    (unsigned long)bits,t
                );
                reason="motor current";robot::continuity::ledger.note(robot::continuity::Code::drive_current,pros::millis(),robot::continuity::Effect::global,port);
                return false;
            }
        }
        if(open_trace||normal_monitor){
            const unsigned now=pros::millis();
            const bool high=ma>2000;
            if(capture){
                errno=0;
                const auto limit=pros::c::motor_get_current_limit(port);
                if(errno||limit<=0||limit>2500){
                    telemetry::printf("DRIVE CURRENT LIMIT INVALID port=%d limit_ma=%ld\n",port,(long)limit);
                    // Read-only diagnostic; never change the native firmware current limit.
                    // Diagnostic limit read failure alone must not reject valid motor health.
                }
                telemetry::printf("DRIVE NATIVE CURRENT port=%d limit_ma=%ld draw_ma=%ld\n",port,(long)limit,(long)ma);
                last_drive_current_log[port]=now;
            }
            if(!capture&&high&&(driver_only?now-last_drive_current_log[port]>=1000u:(!drive_current_warning[port]||now-last_drive_current_log[port]>=250u))){
                telemetry::printf("DRIVE CURRENT WARNING port=%d ma=%ld; native limit retained\n",port,(long)ma);
                last_drive_current_log[port]=now;
            }
            drive_current_warning[port]=high;
        }
    }

    return true;
}

// Entry/rearm is already at confirmed zero. Retry only failed critical reads,
// never a dangerous valid flag/temperature/current or a fabricated cached value.
bool driver_health_ready(bool recovery=false){
    const unsigned passes=recovery?3u:1u;
    for(unsigned pass=0;pass<passes;++pass){
        if(!driver_mode()||!native_health(false,false,true))return false;
        if(pass+1<passes)pros::delay(10);
    }
    return true;
}
// Keyboard input is diagnostic-only. The separate low-priority reader may
// block on serial stdin without blocking the route recorder or motor control.
std::atomic<unsigned> route_keyboard_session{0};
std::atomic<unsigned> route_keyboard_pending{0};
std::atomic<unsigned> calibration_control_session{0};
std::atomic<int> calibration_control{0};
pros::Mutex calibration_menu_mutex;
robot::pinnacle::MenuCommand calibration_menu_pending{};
void route_keyboard_reader(void*){
    if constexpr(robot::quiet_match::enabled){
        for(;;){
            if(!pros::competition::is_disabled()){pros::delay(50);continue;}
            unsigned char key=0;
            const auto n=::read(STDIN_FILENO,&key,1);
            if(n==1&&pros::competition::is_disabled()&&(key=='D'||key=='d'))telemetry::request_auton_replay();
            pros::delay(20);
        }
    }
    robot::pinnacle::CalibrationMenu menu;
    robot::test_menu::Parser powered_menu;
    unsigned previous_space=0;
    bool seen_space=false;
    unsigned last_session=0;
    for(;;){
        unsigned char key=0;
        const unsigned read_session=route_keyboard_session.load();
        const auto n=::read(STDIN_FILENO,&key,1);
        if(n!=1){pros::delay(20);continue;}
        if constexpr(robot::test_menu::enabled){
            using namespace robot::test_menu;
            const auto mode=powered_test_mode();
            if(!powered_menu.collecting()&&(key=='D'||key=='d')){telemetry::request_auton_replay();continue;}
            const auto command=powered_menu.feed(static_cast<char>(key),mode.disabled&&mode.connected&&mode.switch_connected&&maySelect(mode));
            if(command.action==Action::help){telemetry::printf("TEST MENU: disabled physical switch only; type :test=<name> then Enter; one-shot; enable AUTON to execute\n");for(unsigned i=1;i<unsigned(Test::count);++i)telemetry::printf("TEST NAME %s\n",name(Test(i)));}
            else if(command.action==Action::select){const auto fresh_mode=powered_test_mode();const bool armed=fresh_mode.disabled&&fresh_mode.connected&&fresh_mode.switch_connected&&selection.arm(command.test,pros::millis(),fresh_mode);telemetry::printf("TEST SELECT %s %s; physically align robot before Timed Run\n",name(command.test),armed?"armed":"rejected");}
            else if(command.action==Action::cancel||command.action==Action::invalid){selection.clear();telemetry::printf("TEST SELECT cleared; %s\n",command.action==Action::cancel?"cancelled":"invalid command");}
            continue;
        }
        // Explicit read-only post-run dump; never issues actuator commands.
        if(!robot::pinnacle::config::calibration_only && (key=='D'||key=='d')){telemetry::request_auton_replay();continue;}
        if(robot::pinnacle::config::calibration_only){
            const unsigned session=route_keyboard_session.load();
            const bool allowed=read_session&&read_session==session&&recorder_menu_allowed();
            const bool collecting=menu.collecting();
            const auto command=menu.feed(static_cast<char>(key),session,allowed);
            if(!allowed)continue;
            if(command.action!=robot::pinnacle::MenuAction::none){
                if(calibration_menu_mutex.take(0)){
                    if(calibration_menu_pending.action==robot::pinnacle::MenuAction::none)calibration_menu_pending=command;
                    else telemetry::printf("CAL MENU BUSY: retry command\n");
                    calibration_menu_mutex.give();
                }else telemetry::printf("CAL MENU BUSY: retry command\n");
                continue;
            }
            if(collecting||menu.collecting()||key==':'||key=='\r'||key=='\n')continue;
        }
        if(robot::pinnacle::config::calibration_only||robot::pinnacle::config::calibration_mode!=robot::pinnacle::Mode::off){
            if(!read_session||read_session!=route_keyboard_session.load())continue;
            if(key=='c'||key=='r'){calibration_control.store(key);calibration_control_session.store(read_session);continue;}
        }
        if(key!=' ')continue;
        const unsigned now=pros::millis();
        const unsigned session=route_keyboard_session.load();
        // Suppress OS key-repeat bursts; brief taps over 1.1 s apart mark.
        if(session!=last_session){seen_space=false;last_session=session;}
        const unsigned debounce=!robot::pinnacle::config::calibration_only&&robot::pinnacle::config::calibration_mode==robot::pinnacle::Mode::off?1100u:80u;
        const bool fresh=!seen_space || now-previous_space>=debounce;
        previous_space=now;seen_space=true;
        if(session!=0 && fresh)route_keyboard_pending.store(session);
    }
}
void route_recorder(void*){
    unsigned status_at=0,diagnostic_route_at=0;
    int previous_optical_availability=-1;
    unsigned optical_log_at=0,detail_at=0,quiet_at=0;bool quiet=false;
    lemlib::Pose previous_pose{NAN,NAN,NAN};
    bool recording = false;
    bool recording_passive = false;
    bool previous_r2 = true;

    unsigned start = 0;
    unsigned last_sample = 0;
    unsigned waypoint = 0;
    unsigned session = 0;

    for(;;){
        const unsigned now = pros::millis();
        robot::motor_health::sample_next(now);
        {
            static unsigned health_at=0;
            if(pros::competition::is_disabled()&&owner.load()==Owner::none&&now-health_at>=(robot::quiet_match::enabled?5000u:3000u)){
                health_at=now;
                telemetry::printf("ODOM STATUS ready=%d started=%d drive_feedback=%d failure=%s port=%d runtime_ready=%d mechanisms=%d latched=%d stop=%s pending=%s\n",
                    int(odom_ready.load()),int(odom_started.load()),int(drive_feedback_ready.load()),
                    odom_failure.load(),odom_failure_port.load(),int(ready.load()),int(mechanisms_ready.load()),int(faulted.load()),reason.load(),
                    robot::test_menu::name(robot::test_menu::selection.pending(now)));
            }
        }


        if(!robot::quiet_match::enabled&&now-status_at>=200){
            status_at=now;unsigned devices=0;unsigned bit=0;
            static unsigned ledger_at=0;
            if(now-ledger_at>=10000u){ledger_at=now;
                for(unsigned code=1;code<unsigned(robot::continuity::Code::count);++code){const auto e=robot::continuity::ledger.read(robot::continuity::Code(code),now);if(e.count)telemetry::printf("CONTINUITY id=%s effect=%u first=%u last=%u count=%u duration=%u active=%d port=%u recovery_attempted=%u recovery_accepted=%u pending_stop=%d owner=%u reason=%s\n",robot::continuity::names[code],unsigned(e.effect),e.first,e.last,e.count,e.duration,e.active,e.detail,e.recoveries,e.accepted,stop_pending.load(),unsigned(owner.load()),reason.load());}
            }
            for(int port:{8,9,10,18}){errno=0;const auto type=pros::c::get_plugged_type(port);if(!errno&&type==(port==18?pros::c::E_DEVICE_OPTICAL:pros::c::E_DEVICE_DISTANCE))devices|=1u<<bit;++bit;}
            if((owner.load()!=Owner::driver||robot::pinnacle::calibrationMode()!=robot::pinnacle::Mode::off)&&odom_ready.load()){const auto p=(odom_ready.load()?chassis.getPose():lemlib::Pose(NAN,NAN,NAN));motion_log::publish_driver_sample(p.x,p.y,p.theta,mechanisms_ready.load()?mechanism_hw.lift_position():NAN,"UNKNOWN",now,0,std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.theta));}
            const auto& w=rapid::workflow();
            motion_log::publish_dashboard(pros::competition::is_disabled()?"DISABLED":pros::competition::is_autonomous()?"AUTONOMOUS":robot::pinnacle::config::calibration_only?(passive_recorder_allowed()?"PASSIVE CAL":standalone_driver_mode()?"CALIBRATION":"CAL LOCKED"):"DRIVER",reason.load(),ready.load()&&!faulted.load(),mechanisms_ready.load(),odom_ready.load(),robot::pinnacle::config::calibration_only?robot::pinnacle::calibrationInstruction():robot::test_menu::enabled?robot::test_menu::name(robot::test_menu::selection.pending(now)):"NORMAL DRIVER",robot::pinnacle::calibrationStep(),robot::pinnacle::calibrationLatestId(),devices,robot::pinnacle::calibrationLatestLift(),robot::pinnacle::calibrationRejection(),session);
        }
        const bool passive = passive_recorder_allowed();
        const bool active = passive || (ready.load() && !faulted.load() &&
            owner.load() == Owner::driver && driver_mode());
        if(recording && recording_passive!=passive){
            // Separate powered/passive evidence and reject stale marks.
            robot::pinnacle::calibrationEnd();recording=false;
            route_keyboard_session.store(0);route_keyboard_pending.store(0);
            telemetry::printf("ROUTE END access transition\n");
        }

        if(!active){
            robot::pinnacle::calibrationEnd();
            calibration_control_session.store(0);
            {if(calibration_menu_mutex.take(0)){calibration_menu_pending={};calibration_menu_mutex.give();}}
            route_keyboard_session.store(0);
            route_keyboard_pending.store(0);
            if(recording){
                telemetry::printf("ROUTE END\n");
            }

            recording = false;
            previous_r2 = true;
            pros::delay(20);
            continue;
        }

        if(!recording){
            recording = true;recording_passive=passive;quiet=false;previous_pose={NAN,NAN,NAN};
            start = now;
            last_sample = now - 100;
            waypoint = 0;
            previous_r2 = true;

            route_keyboard_pending.store(0);
            if(++session==0)++session;
            route_keyboard_session.store(session);
            telemetry::printf("ROUTE START units=inches,degrees clock_ms=%u access=%s\n",start,passive?"PASSIVE_NO_OUTPUT":"DRIVER");
            if(passive)telemetry::printf("PASSIVE CAL: observer only; no driver ownership; :free and Space/R2 record; do not move a loaded lift by hand\n");
            if(robot::pinnacle::config::calibration_only)telemetry::printf("CAL ONLY READY: continuous pose recorder in mode 0; R2 or Space marks; :menu optional; no powered autonomous\n");
            else if constexpr(robot::quiet_match::enabled)telemetry::printf("ROUTE READY: R2 records a waypoint; automatic driver pose samples\n");
            else if constexpr(!robot::test_menu::enabled)telemetry::printf("ROUTE KEYBOARD READY: Space or R2 marks a waypoint; tap Space at least 1.1s apart\n");
        }

        if(robot::pinnacle::config::shadow_localization_enabled){
            const auto q=(odom_ready.load()?chassis.getPose():lemlib::Pose(NAN,NAN,NAN));bool stationary=true;
            for(int p:{6,4,3,2}){errno=0;const double rpm=pros::c::motor_get_actual_velocity(p);stationary&=!errno&&std::isfinite(rpm)&&std::abs(rpm)<=robot::pinnacle::config::stationary_rpm;}
            robot::pinnacle::shadowTick(now,{q.x,q.y,q.theta},mechanism_hw.lift_position(),stationary);
        }
        if(now-optical_log_at>=250){
            robot::toggle_auto::Diagnostic snapshot;bool copied=false;
            if(mechanism_mutex.take(0)){snapshot=robot::toggle_auto::diagnostic();mechanism_mutex.give();copied=true;}
            if(copied){optical_log_at=now;const int available=snapshot.valid?1:0;if(available||robot::pinnacle::rawDiagnostics()||available!=previous_optical_availability)robot::toggle_auto::printDiagnostic(snapshot);previous_optical_availability=available;}
        }

        errno = 0;
        const int r2 = hw::controller.get_digital(
            pros::E_CONTROLLER_DIGITAL_R2
        );

        const bool button_valid =
            !errno && (r2 == 0 || r2 == 1);

        const bool keyboard_mark = route_keyboard_pending.exchange(0)==session;
        const bool mark = keyboard_mark ||
            (button_valid && r2 == 1 && !previous_r2);

        previous_r2 = !button_valid || r2 == 1;

        if(robot::pinnacle::config::calibration_only||robot::pinnacle::config::calibration_mode!=robot::pinnacle::Mode::off){
            const auto q=(odom_ready.load()?chassis.getPose():lemlib::Pose(NAN,NAN,NAN));
            const bool feedback_valid=odom_ready.load(); // Sensor evidence does not require powered mechanism availability.
            int commanded_claw=-1;
            double commanded_lift=robot::pinnacle::unknown;
            if(mechanism_mutex.take(0)){
                const auto st=mechanism_controller.status();
                commanded_lift=st.lift.target;
                if(st.claw_known)commanded_claw=st.claw_open?1:0;
                mechanism_mutex.give();
            }
            const int control=calibration_control_session.exchange(0)==session?calibration_control.exchange(0):0;
            robot::pinnacle::MenuCommand command{};
            if(robot::pinnacle::config::calibration_only){if(calibration_menu_mutex.take(0)){command=calibration_menu_pending;calibration_menu_pending={};calibration_menu_mutex.give();}}
            if(robot::pinnacle::config::calibration_only&&command.action==robot::pinnacle::MenuAction::none){
                const int action=rapid::take_ui_action(session);command.session=session;
                using A=robot::pinnacle::MenuAction;
                switch(action){case 1:command.action=A::guided;break;case 2:command.action=A::free;break;case 3:command.action=A::undo;break;case 4:command.action=A::retry;break;case 5:command.action=A::reset;break;case 6:command.action=A::review;break;default:break;}
            }
            const bool menu_event=command.action!=robot::pinnacle::MenuAction::none;
            // Initialize recorder session before applying commands; suppress coincident marks.
            robot::pinnacle::calibrationTick(session,now,mark&&!menu_event,menu_event?0:control,feedback_valid?robot::pinnacle::Pose{q.x,q.y,q.theta}:robot::pinnacle::Pose{NAN,NAN,NAN},mechanism_hw.lift_position(),commanded_claw,commanded_lift);
            if(menu_event)robot::pinnacle::calibrationMenu(command,recorder_menu_allowed());
            // CONTINUOUS_CAL_RECORDER_V1: idle calibration uses the ordinary route recorder.
            // Named measurement modes retain their original behavior.
            if(menu_event||robot::pinnacle::calibrationMode()!=robot::pinnacle::Mode::off){pros::delay(20);continue;}
        }
        if(now - last_sample >= (robot::pinnacle::config::calibration_only?rapid::pose_interval_ms:robot::quiet_match::enabled?500u:100u) || mark){
            last_sample = now;

            const auto pose = (odom_ready.load()?chassis.getPose():lemlib::Pose(NAN,NAN,NAN));
            const double lift = mechanism_hw.lift_position();

            const char* claw_state = "UNKNOWN";
            double lift_target = robot::pinnacle::unknown;

            if(mechanism_mutex.take(0)){
                const auto status = mechanism_controller.status();
                lift_target = status.lift.target;

                if(status.claw_known){
                    claw_state = status.claw_open
                        ? "OPEN" : "CLOSED";
                }

                mechanism_mutex.give();
            }

            const bool valid = odom_ready.load() &&
                std::isfinite(pose.x) &&
                std::isfinite(pose.y) &&
                std::isfinite(pose.theta) &&
                std::isfinite(lift);

            const bool pose_still=valid&&std::isfinite(previous_pose.x)&&std::hypot(pose.x-previous_pose.x,pose.y-previous_pose.y)<.05&&std::abs(std::remainder(pose.theta-previous_pose.theta,360.0))<.2;
            if(pose_still){if(!quiet){quiet=true;quiet_at=now;}}else quiet=false;previous_pose=pose;
            if(mark) ++waypoint;
            if(keyboard_mark) telemetry::printf("ROUTE MARK SOURCE=SPACE id=%u\n",waypoint);

            motion_log::publish_driver_sample(pose.x, pose.y, pose.theta, lift,
                claw_state, now - start, waypoint, odom_ready.load() && std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta));

            if(!robot::test_menu::enabled||mark||now-diagnostic_route_at>=1000u){
            diagnostic_route_at=now;
            telemetry::printf(
                "ROUTE %s id=%u ms=%u valid=%d "
                "x=%.3f y=%.3f h=%.2f lift=%.2f claw=%s toggle_cmd=%d\n",
                mark ? "WAYPOINT" : "SAMPLE",
                waypoint,
                now - start,
                valid ? 1 : 0,
                pose.x,
                pose.y,
                pose.theta,
                lift,
                claw_state,
                recorded_toggle_command.load()
            );
            }
            // Read-only ranges on explicit stationary marks in normal driver mode.
            if(mark && !robot::pinnacle::config::calibration_only && valid && pose_still){
                for(int i=0;i<3;++i){
                    const auto r=robot::pinnacle::readRange(i);
                    telemetry::printf("ROUTE RANGE id=%u port=%d ms=%u mm=%d confidence=%d size=%d device=%d valid=%d error=%d\n",waypoint,robot::pinnacle::config::distance_ports[i],r.timestamp-start,r.mm,r.confidence,r.size,(int)r.device,(int)r.valid,r.error);
                }
            }
            // Additional read-only telemetry only in Interface 9. No actuator writes.
            if(robot::pinnacle::config::calibration_only && (mark || now-detail_at>=rapid::detail_interval_ms)){
                detail_at=now;
                if(mark && !keyboard_mark) telemetry::printf("ROUTE MARK SOURCE=R2 id=%u\n",waypoint);
                errno=0; const auto p5=pros::c::rotation_get_position(5); const int e5=errno;
                errno=0; const auto p7=pros::c::rotation_get_position(7); const int e7=errno;
                errno=0; const auto p16=pros::c::rotation_get_position(16); const int e16=errno;
                errno=0; const double imu=pros::c::imu_get_rotation(20); const int ei=errno;
                double rpm[4]; int rpm_error[4]; unsigned j=0;
                for(int port:{6,4,3,2}){
                    errno=0; rpm[j]=pros::c::motor_get_actual_velocity(port); rpm_error[j]=errno;
                    if(rpm_error[j]||!std::isfinite(rpm[j]))rpm[j]=robot::pinnacle::unknown;
                    ++j;
                }
                bool raw_valid=!e5&&!e7&&!e16&&!ei&&p5!=PROS_ERR&&p7!=PROS_ERR&&p16!=PROS_ERR&&std::isfinite(imu);bool rpm_still=true;
                for(unsigned k=0;k<4;++k){raw_valid&=!rpm_error[k]&&std::isfinite(rpm[k]);rpm_still&=std::isfinite(rpm[k])&&std::abs(rpm[k])<=robot::pinnacle::config::stationary_rpm;}
                if(mark)rapid::capture({waypoint,now-start,{pose.x,pose.y,pose.theta},lift,claw_state[0]=='O'?1:claw_state[0]=='C'?0:-1,valid&&raw_valid,quiet&&rpm_still&&now-quiet_at>=200});
                telemetry::printf("ROUTE DETAIL id=%u ms=%u odom_ready=%d mech_ready=%d lift_target=%.3f p5_cdeg=%ld p7_cdeg=%ld p16_cdeg=%ld imu_deg=%.3f raw_errors=%d/%d/%d/%d rpm6=%.2f rpm4=%.2f rpm3=%.2f rpm2=%.2f rpm_errors=%d/%d/%d/%d\n",
                    waypoint,now-start,(int)odom_ready.load(),(int)mechanisms_ready.load(),lift_target,
                    (long)p5,(long)p7,(long)p16,imu,e5,e7,e16,ei,rpm[0],rpm[1],rpm[2],rpm[3],
                    rpm_error[0],rpm_error[1],rpm_error[2],rpm_error[3]);
                if(mark){
                    for(int i=0;i<3;++i){
                        const auto r=robot::pinnacle::readRange(i);
                        telemetry::printf("ROUTE RANGE id=%u port=%d ms=%u mm=%d confidence=%d size=%d device=%d valid=%d error=%d\n",
                            waypoint,robot::pinnacle::config::distance_ports[i],r.timestamp-start,r.mm,r.confidence,r.size,(int)r.device,(int)r.valid,r.error);
                    }
                }
            }
        }

        pros::delay(20);
    }
}

void drain_native(){
    if(!odom_started.load())return; // No native motion can have started without odometry startup.
    // Cancellation is not a join in 0.5.6. Keep output revoked while a synchronous
    // zero-speed stock motion obtains/releases the native motion mutex.
    chassis.cancelAllMotions();
    auto p=chassis.getPose();
    chassis.turnToHeading(std::isfinite(p.theta)?p.theta:0,1,{.maxSpeed=0},false);
}
void service_pending_stop(){
    if(!stop_pending.load())return;
    bool drive=false,mechanisms=false;
    if(output_mutex.take(0)){drive=raw_zero();output_mutex.give();}
    if(mechanism_mutex.take(0)){
        robot::toggle_auto::cancel();stationary_mechanism_active=false;driver_mechanism_session=false;auton_mechanism_session=false;
        mechanism_controller.stop();const bool lift=mechanism_hw.write_lift({});const bool toggle=mechanism_hw.write_toggle(0);
        mechanisms=lift&&toggle;record_toggle_command(toggle?0:999);mechanism_mutex.give();
    }
    // Retain the latch/reason: acknowledgement is not permission to resume.
    if(drive&&mechanisms)stop_pending=false;
}
bool pause_driver_reads(){
    // No lifetime budget for a transient read failure; the driver remains at zero until fresh health and neutral.
    driver_read_hold=true;
    {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}if(!raw_zero())return false;}
    robot::stop_mechanisms();
    if(stop_pending.load()||faulted||owner!=Owner::driver||!driver_mode()||!driver_health_ready(true))return false;
    reason="driver read hold: neutral required";
    robot::continuity::ledger.note(robot::continuity::Code::drive_read,pros::millis(),robot::continuity::Effect::degraded);
    return true;
}
void monitor(void*){
    unsigned previous_mode=256;
    for(;;){
        // Non-actuating transition trace, outside control locks. It establishes
        // actual Timed Run flags rather than assuming a physical-switch mask.
        const unsigned status=pros::competition::get_status();
        if(status!=previous_mode){
            previous_mode=status;
            const auto mode=robot::competition::decodeStatus(status);
            robot::competition::observeMode(mode,pros::millis());
            telemetry::printf("MODE STATUS ms=%u raw=%u disabled=%d auton=%d connected=%d field=%d switch=%d owner=%u session=%d\n",
                (unsigned)pros::millis(),status,int(mode.disabled),int(mode.autonomous),
                int(mode.connected),int(mode.field),int(mode.physical_switch),unsigned(owner.load()),
                int(robot::competition::active()));
        }
        service_pending_stop();
        if(owner.load()!=Owner::none){
            Lock transition(transition_mutex,0);if(!transition){pros::delay(5);continue;}
            const auto mode=owner.load();
            if(mode!=Owner::none){
                // Driver loop already validates its feedback every tick; don't duplicate those reads here.
                const bool sensor_ok=mode!=Owner::autonomous||robot::sensors_healthy();
                const bool auton_ok=mode!=Owner::autonomous||(auton_mode()&&emergency_clear()&&!low_power_expired()&&native_health());
                static unsigned driver_health_at=0;
                bool driver_health_ok=true;
                if(mode==Owner::driver&&driver_mode()&&pros::millis()-driver_health_at>=50u){driver_health_at=pros::millis();driver_health_ok=native_health(false,false,true);}
                if(mode==Owner::driver&&!driver_health_ok){const char* why=reason.load();const bool read_error=std::strcmp(why,"motor communication")==0||std::strcmp(why,"motor temperature read")==0||std::strcmp(why,"motor current read")==0;if(read_error&&!driver_read_hold.load()&&pause_driver_reads())driver_health_ok=true;}
                const bool driver_ok=mode!=Owner::driver||(driver_mode()&&pros::millis()-driver_beat.load()<=100&&driver_health_ok);
                if((mode==Owner::lift_test||pinnacle_active.load()) && (!auton_mode()||!emergency_clear()||
                    pros::millis()-lift_test_beat.load()>100u||
                    pros::millis()-lift_test_started.load()>=(pinnacle_active.load()?active_pinnacle_deadline_ms.load():lift_test_deadline_ms))){
                    const char* cause=!auton_mode()?"lift/pinnacle mode":!emergency_clear()?"lift/pinnacle A/controller":pros::millis()-lift_test_beat.load()>100u?"lift/pinnacle heartbeat":"lift/pinnacle deadline";
                    telemetry::printf("PINNACLE MONITOR STOP cause=%s heartbeat_age=%u elapsed=%u\n",cause,pros::millis()-lift_test_beat.load(),pros::millis()-lift_test_started.load());
                    revoke(cause,true);
                    if(mode==Owner::autonomous)chassis.cancelAllMotions();
                }
                if(!sensor_ok||!auton_ok||!driver_ok){
                    const char* cause=!sensor_ok?"sensor failure":!auton_ok?(!auton_mode()?"competition mode":!emergency_clear()?"A/disconnected":low_power_expired()?"low-power deadline":reason.load()):!driver_health_ok?reason.load():driver_mode()?"driver heartbeat":"competition mode";
                    revoke(cause,!sensor_ok||(mode==Owner::driver&&driver_mode()&&!driver_ok));
                    if(mode==Owner::autonomous)chassis.cancelAllMotions();
                }
            }
        }
        {
            Lock transition(transition_mutex,0);if(!transition){pros::delay(5);continue;}
            // Stationary lift/toggle service has no drive owner. It still needs
            // the same independent watchdog, A and competition-mode stop.
            if(stationary_mechanism_active.load()&&owner==Owner::none&&
               (!driver_mode()||!emergency_clear()||pros::millis()-driver_beat.load()>100u)){
                robot::stop_mechanisms();
                telemetry::printf("STATIONARY MECHANISMS STOP: mode/A/controller/heartbeat\n");
            }
            bool mechanism_failed = false;

            {
                Lock lock(mechanism_mutex,0);

                // Independent zero enforcement when a normal driver session
                // loses its drive owner or becomes faulted before the next tick.
                if(lock&&driver_mechanism_session&&!stationary_mechanism_active.load()&&
                   (owner!=Owner::driver||faulted||!driver_mode())){
                    driver_mechanism_session=false;mechanism_controller.stop();
                    const bool l=mechanism_hw.write_lift({}),t=mechanism_hw.write_toggle(0);
                    record_toggle_command(t?0:999);
                    if(!l||!t){owner=Owner::none;faulted=true;stop_pending=true;reason="zero unconfirmed";}
                }
                if(lock&&auton_mechanism_session){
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
    Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return PROS_ERR;}
    if(robot::motor_health::drive_fault_active()){owner=Owner::none;faulted=true;reason="motor protective fault";raw_zero();return PROS_ERR;}
    if(owner!=Owner::autonomous||!auton_mode()||faulted||!emergency_clear()||low_power_expired())return PROS_ERR;
    // Only the explicitly selected supervised fault-2 option has a hardware envelope.
    if(low_power&&(command < -30||command > 30)){owner=Owner::none;reason="low-power envelope exceeded";raw_zero();return PROS_ERR;}
    const int result=pros::MotorGroup::move(command);
    for(int p:this==&hw::right?std::array<int,2>{-3,2}:std::array<int,2>{-6,4})robot::motor_health::command(p,(p<0?-1:1)*command*12000/127,1,pros::millis(),result==1&&!errno);
    (this==&hw::right?right_command:left_command)=command;
    if(result!=1){owner=Owner::none;faulted=true;reason="drive write";raw_zero();}
    return result;
}
std::int32_t DriveMotors::move_voltage(std::int32_t mv)const{
    Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return PROS_ERR;}
    if(robot::motor_health::drive_fault_active()){owner=Owner::none;faulted=true;reason="motor protective fault";raw_zero();return PROS_ERR;}
    if(owner!=Owner::autonomous||!auton_mode()||faulted||!emergency_clear()||low_power_expired())return PROS_ERR;
    if(low_power&&(mv < -2834||mv > 2834)){owner=Owner::none;reason="low-power envelope exceeded";raw_zero();return PROS_ERR;}
    const int result=pros::MotorGroup::move_voltage(mv);
    for(int p:this==&hw::right?std::array<int,2>{-3,2}:std::array<int,2>{-6,4})robot::motor_health::command(p,(p<0?-1:1)*mv,1,pros::millis(),result==1&&!errno);
    if(result!=1){owner=Owner::none;faulted=true;reason="drive write";raw_zero();}
    else (this==&hw::right?right_command:left_command)=static_cast<int>(std::lround(mv*127.0/12000.0));
    return result;
}
std::int32_t DriveMotors::brake()const{
    Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return PROS_ERR;}
    if(robot::motor_health::drive_fault_active()){owner=Owner::none;faulted=true;reason="motor protective fault";raw_zero();return PROS_ERR;}
    if(owner!=Owner::autonomous||!auton_mode()||faulted||!emergency_clear()||low_power_expired())return PROS_ERR;
    const int result=pros::MotorGroup::brake();
    for(int p:this==&hw::right?std::array<int,2>{3,2}:std::array<int,2>{6,4})robot::motor_health::command(p,0,1,pros::millis(),result==1&&!errno);
    if(result!=1){owner=Owner::none;faulted=true;reason="swing brake write";raw_zero();}
    else (this==&hw::right?right_command:left_command)=0;
    return result;
}
std::int32_t DriveMotors::set_brake_mode_all(pros::MotorBrake mode)const{
    Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return PROS_ERR;}if(robot::motor_health::drive_fault_active()){owner=Owner::none;faulted=true;reason="motor protective fault";raw_zero();return PROS_ERR;}
    if(owner!=Owner::autonomous||!auton_mode()||faulted||!emergency_clear()||low_power_expired())return PROS_ERR;
    driver_brake_known=false; // next driver session must write its own mode
    const int result=pros::MotorGroup::set_brake_mode_all(mode);
    if(result!=1){owner=Owner::none;faulted=true;reason="native brake mode write";raw_zero();}
    return result;
}
std::int32_t DriveMotors::set_brake_mode_all(pros::motor_brake_mode_e_t mode)const{return set_brake_mode_all(static_cast<pros::MotorBrake>(mode));}
namespace robot {
static bool validate_sensors(bool diagnostic_reanchor){
    if(!odom_started.load()||!drive_feedback_ready.load()||(!odom_ready.load()&&!diagnostic_reanchor)){
        telemetry::printf("SENSOR HEALTH BLOCK prior=%s port=%d odom_ready=%d odom_started=%d drive_feedback_ready=%d\n",
            odom_failure.load(),odom_failure_port.load(),(int)odom_ready.load(),(int)odom_started.load(),(int)drive_feedback_ready.load());
        return false;
    }
    // While outputs are revoked, allow a short delayed retry of an API read
    // error. During powered ownership retain the original immediate retries.
    // Never accept a successful read of an incorrect configuration.
    const bool idle=owner.load()==Owner::none;
    const auto fresh=[&](const char* check,int port,auto read,auto valid,double expected){
        for(unsigned i=0;i<(idle?4u:2u);++i){
            errno=0;const auto value=read();const int error=errno;
            if(!error&&valid(value)){
                if(i&&idle)telemetry::printf("SENSOR HEALTH RETRY OK check=%s port=%d attempt=%u\n",check,port,i+1);
                return true;
            }
            if(i+1==(idle?4u:2u)){
                odom_failure=check;odom_failure_port=port;
                telemetry::printf("SENSOR HEALTH FAIL check=%s port=%d value=%.6f expected=%.6f errno=%d attempts=%u\n",
                    check,port,static_cast<double>(value),expected,error,i+1);
                return false;
            }
            if(idle&&i>=1&&owner.load()==Owner::none)pros::delay(20);
        }
        return false;
    };
    const auto invalid=[](){odom_ready=false;return false;};
    for(auto* group:{&hw::left,&hw::right})for(unsigned i=0;i<2;++i){
        const int expected=group==&hw::left?robot_config::drive::left_ports[i]:robot_config::drive::right_ports[i];
        const int port=std::abs(expected);
        // Static configuration is checked at initialization and entry at zero output,
        // not on every active monitor tick. Live encoder feedback is still checked.
        if(idle){
            if(!fresh("drive port mapping",port,[&]{return group->get_port(i);},[&](auto v){return v==expected;},expected))return invalid();
            if(!fresh("drive gearing",port,[&]{return group->get_gearing(i);},[](auto v){return v==pros::MotorGears::blue;},static_cast<double>(pros::MotorGears::blue)))return invalid();
            if(!fresh("drive encoder units",port,[&]{return group->get_encoder_units(i);},[](auto v){return v==pros::MotorUnits::rotations;},static_cast<double>(pros::MotorUnits::rotations)))return invalid();
        }
        if(!fresh("drive encoder position",port,[&]{return group->get_position(i);},[](auto v){return std::isfinite(v);},NAN))return invalid();
    }
    if(!fresh("IMU status",20,[]{return pros::c::imu_get_status(20);},[](auto v){return commissioning::imu_status_ready(static_cast<unsigned>(v));},NAN))return invalid();
    if(!fresh("IMU rotation",20,[]{return hw::imu.get_rotation();},[](auto v){return std::isfinite(v);},NAN))return invalid();
    for(int port:{7,5})if((port!=5||hw::horizontal_tracking_required())&&!fresh(port==7?"P7 tracking position":"P5 tracking position",port,[&]{return pros::c::rotation_get_position(port);},[](auto v){return v!=PROS_ERR;},NAN))return invalid();
    const auto q=chassis.getPose();
    if(!std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.theta)){
        odom_failure="nonfinite pose";odom_failure_port=0;
        telemetry::printf("SENSOR HEALTH FAIL check=pose x=%.6f y=%.6f theta=%.6f\n",q.x,q.y,q.theta);
        return invalid();
    }
    return true;
}
bool sensors_healthy(){return validate_sensors(false);}

// Only isolated, explicitly aligned origin diagnostics may discard a stale pose.
// Called with transition mutex held, verified drive zero, no motion ownership.
// Never re-anchor an ordinary route, clear a safety latch or reset raw sensors.
static bool recover_diagnostic_origin(){
    if(odom_ready.load()&&sensors_healthy())return true;
    if(!odom_started.load()||!drive_feedback_ready.load()||faulted.load()||stop_pending.load()||owner.load()!=Owner::none||!auton_mode()||!emergency_clear())return false;
    if(!validate_sensors(true))return false;
    for(unsigned sample=0;sample<3;++sample){
        if(!auton_mode()||!emergency_clear()||faulted.load()||stop_pending.load()||owner.load()!=Owner::none)return false;
        for(int port:{6,4,3,2}){
            errno=0;const double rpm=pros::c::motor_get_actual_velocity(port);
            if(errno||!std::isfinite(rpm)||std::abs(rpm)>5.0){odom_failure="diagnostic stationary feedback";odom_failure_port=port;return false;}
        }
        if(sample<2)pros::delay(20);
    }
    if(!auton_mode()||!emergency_clear()||faulted.load()||stop_pending.load()||!validate_sensors(true))return false;
    chassis.setPose(0,0,0);odom_ready=true;
    if(!sensors_healthy())return false;
    odom_failure="none";odom_failure_port=0;
    telemetry::printf("SENSOR HEALTH RECOVERED: fresh valid sensors; stationary aligned diagnostic origin re-anchored; no raw sensor reset\n");
    return true;
}

void initialize_robot(){
    static bool attempted=false;
    if(attempted)return;attempted=true;
    telemetry::initialize();
    // Restore the Dec 1 observer startup order. Keep display and observer
    // diagnostics available even if hardware initialization returns early.
    const auto start_observers=+[](){
    motion_log::initialize_display();
    static pros::Task recorder(
    route_recorder,
    nullptr,
    TASK_PRIORITY_DEFAULT - 1,
    TASK_STACK_DEPTH_DEFAULT,
    "route recorder"
);
if(!static_cast<pros::task_t>(recorder))continuity::ledger.note(continuity::Code::task_recorder,pros::millis(),continuity::Effect::local);
    {
        static pros::Task keyboard(route_keyboard_reader,nullptr,
            TASK_PRIORITY_DEFAULT - 2,TASK_STACK_DEPTH_DEFAULT,"route keyboard");
        if(!static_cast<pros::task_t>(keyboard))continuity::ledger.note(continuity::Code::task_keyboard,pros::millis(),continuity::Effect::local);
    }
    if constexpr(robot::test_menu::enabled)telemetry::printf("TEST UI: serial :test=menu or Brain; disabled switch to select; enabled AUTON to execute\n");
    };
    struct ObserverStartup { void (*start)(); ~ObserverStartup(){start();} } observers{start_observers};

    telemetry::printf("2474V STARTUP COMPAT V1: observers after hardware initialization; health detail 5s or change\n");
    telemetry::printf("2474V ALLIANCE=%s automatic Toggle %s\n",toggle_auto::allianceName(),toggle_auto::config.qualified?"enabled supervised trial":"disabled");
    const auto block=[](const char* msg){reason=msg;telemetry::printf("INIT BLOCK %s\n",msg);};
    telemetry::printf("2474V LEMLIB MATCH CONTINUITY V9: keep stationary; lift physically at match-start reference\n");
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
    for(int port:{6,4,3,2})if(!installed(port,pros::c::E_DEVICE_MOTOR)){block("drive device discovery");return;}
    if(!raw_zero()){block("drive zero");return;}
    bool encoder_ok=true;
    for(auto* group:{&hw::left,&hw::right}){
        const char* side=group==&hw::left?"left":"right";
        const auto setup=[&](const char* check,auto write,unsigned attempts){
            for(unsigned i=0;i<attempts;++i){
                errno=0;const auto rc=write();const int error=errno;
                if(rc==1&&!error)return true;
                telemetry::printf("INIT DRIVE SETUP side=%s check=%s result=%ld errno=%d attempt=%u\n",side,check,(long)rc,error,i+1);
                if(i+1<attempts)pros::delay(20);
            }
            odom_failure=check;return false;
        };
        const bool gearing=setup("startup drive gearing",[&]{return group->set_gearing_all(pros::MotorGears::blue);},3);
        const bool units=setup("startup drive encoder units",[&]{return group->set_encoder_units_all(pros::MotorUnits::rotations);},3);
        const bool tare=setup("startup drive encoder tare",[&]{return group->tare_position_all();},1);
        encoder_ok=encoder_ok&&gearing&&units&&tare;
    }
    drive_feedback_ready=encoder_ok;
    if(!encoder_ok)telemetry::printf("INIT DRIVE WARNING: encoder setup failed; direct voltage arcade only\n");
    const auto warn=[](const char* msg){odom_failure=msg;telemetry::printf("INIT ODOM WARNING %s; autonomous unavailable, manual drive permitted\n",msg);};
    const auto init_odom=[&]()->bool{
        if(!installed(7,pros::c::E_DEVICE_ROTATION)||(hw::horizontal_tracking_required()&&!installed(5,pros::c::E_DEVICE_ROTATION))||!installed(20,pros::c::E_DEVICE_IMU)){warn("device discovery");return false;}
        if(hw::vertical.set_reversed(false)!=1){warn("P7 tracking direction");return false;}
        if(hw::horizontal_tracking_required()){
            if(hw::horizontal.set_reversed(false)!=1){warn("P5 tracking direction");return false;}
        }else{
            const bool p5=installed(5,pros::c::E_DEVICE_ROTATION)&&hw::horizontal.set_reversed(false)==1;
            telemetry::printf("SENSOR OPTIONAL P5 used=0 available=%d; not an odometry prerequisite\n",int(p5));
        }
        // Restore the previously working EAGAIN handling. No second accepted IMU reset.
        observe();bool reset_accepted=false;
        for(unsigned attempt=0;attempt<3&&!observed_calibration&&!reset_accepted;++attempt){
            observe();if(observed_calibration)break;
            errno=0;const int result=hw::imu.reset();const int error=errno;
            if(result==1&&!error){reset_accepted=true;break;}
            if(error!=EAGAIN){warn("IMU reset failed");return false;}
            const auto retry=pros::millis();
            while(pros::millis()-retry<400u&&!observed_calibration){observe();if(!observed_calibration)pros::delay(25);}
        }
        if(!observed_calibration&&!reset_accepted){warn("IMU reset not confirmed");return false;}
        const auto start=pros::millis();unsigned stable=0;
        while(pros::millis()-start<6000&&stable<5){
            pros::delay(50);errno=0;const auto status=static_cast<unsigned>(pros::c::imu_get_status(20));const bool status_ok=!errno&&commissioning::imu_status_ready(status);
            errno=0;const double yaw=hw::imu.get_rotation();stable=status_ok&&!errno&&std::isfinite(yaw)?stable+1:0;
        }
        if(stable<5){warn("IMU calibration failed");return false;}
        if(pros::c::imu_tare_rotation(20)!=1){warn("IMU tare failed");return false;}
        // ONLY odometry startup. LemLib creates its fallback tracker and owns the update task.
        chassis.calibrate(false);odom_started=true;pros::delay(50);chassis.setPose(0,0,0);
        odom_ready=true;
        if(!sensors_healthy()){odom_ready=false;telemetry::printf("INIT ODOM WARNING startup sensor health; prior=%s\n",odom_failure.load());return false;}
        odom_failure="none";
        return true;
    };
    if(drive_feedback_ready.load())(void)init_odom();else telemetry::printf("INIT ODOM WARNING drive feedback setup; prior=%s\n",odom_failure.load());
    while(pros::millis()<1500u)pros::delay(10);
    {Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return;}
        mechanisms_ready=mechanism_controller.initialize_driver_startup_once(true,pros::millis());
        if(!mechanisms_ready){
            // Only permit degraded driving after independent zero writes to BOTH mechanisms.
            const bool lift_zero=mechanism_hw.write_lift({});
            const bool toggle_zero=mechanism_hw.write_toggle(0);
            if(!lift_zero||!toggle_zero){block("startup mechanism zero unconfirmed");return;}
            telemetry::printf("INIT MECHANISM WARNING: startup failed, zero confirmed; drive only until reboot\n");
        }else mechanism_controller.authorize_autonomous({autonomous_mechanisms_qualified,autonomous_mechanisms_qualified,autonomous_mechanisms_qualified,autonomous_mechanisms_qualified,autonomous_mechanisms_qualified});
    }
    static pros::Task service(monitor,nullptr,"robot safety/mechanisms");
    if(!static_cast<pros::task_t>(service)){ready=false;faulted=true;reason="safety task creation";robot::continuity::ledger.note(robot::continuity::Code::task_monitor,pros::millis(),robot::continuity::Effect::global);return;}
    ready=true;reason="ready";
    telemetry::printf("READY 2474V: drive=1 odom=%d mechanisms=%d; autonomous uses src/autons.cpp\n",(int)odom_ready.load(),(int)mechanisms_ready.load());
}
void stop_mechanisms(){
    stationary_mechanism_active=false;
    Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return;}
    toggle_auto::cancel();
    mechanism_controller.stop();
    const bool lift_zero=mechanism_hw.write_lift({});const bool toggle_zero=mechanism_hw.write_toggle(0);
    if(!lift_zero||!toggle_zero){owner=Owner::none;faulted=true;stop_pending=true;reason="zero unconfirmed";robot::continuity::ledger.note(robot::continuity::Code::zero_unconfirmed,pros::millis(),robot::continuity::Effect::global);}
    record_toggle_command(toggle_zero?0:999);
    driver_mechanism_session=false;
    auton_mechanism_session=false;
}
void disable_robot(){Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return;}if(!ready)return;revoke("disabled",false);if(odom_started.load())chassis.cancelAllMotions();}
bool prepare_new_autonomous_period(){
    if(!faulted.load())return true;
    Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
    if(!ready||!auton_mode()||!emergency_clear()||stop_pending||!mechanisms_ready||!odom_ready)return false;
    revoke("new autonomous transition",false);drain_native();
    if(stop_pending||!auton_mode()||!emergency_clear())return false;
    low_power=false;
    if(!sensors_healthy()||!native_health(true,false,autons::school_preload_mode()))return false; // school adopts the existing P16 reference, not a near-zero home
    {Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        const bool l=mechanism_hw.write_lift({}),t=mechanism_hw.write_toggle(0);
        if(!l||!t||!mechanism_hw.healthy()||!std::isfinite(mechanism_hw.lift_position()))return false;
        const auto status=mechanism_controller.status();
        if(status.fault||status.lift.mode==mechanisms::LiftMode::fault||!status.claw_known)return false;
    }
    {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}
        if(!raw_zero()||stop_pending||!auton_mode()||!emergency_clear())return false;
        faulted=false;reason="new autonomous entry health verified";
    }
    continuity::ledger.resolve_global(pros::millis());
    telemetry::printf("AUTON ENTRY: previous latch cleared after fresh health and verified zero; no pose reset here\n");
    return true;
}
bool begin_autonomous(bool low,bool diagnostic_origin){
    if(pinnacle::config::calibration_only)return false;
    Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
    if(!ready||faulted||stop_pending.load())return false;
    if(!mechanisms_ready.load()){reason="mechanism home unavailable";return false;}
    revoke("transition",false);drain_native();low_power=low;
    {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}if(faulted||!raw_zero()){reason="autonomous entry zero unconfirmed";return false;}}
    if(!auton_mode()){reason="not autonomous";return false;}
    if(!emergency_clear()){reason="A/disconnected";return false;}
    // Only isolated origin diagnostics may revalidate a previously invalid idle pose.
    // Real electrical, thermal, emergency, and zero-write latches remain unchanged.
    if(!(diagnostic_origin?recover_diagnostic_origin():sensors_healthy())){reason=odom_failure.load();return false;}
    if(!auton_mode()||!emergency_clear()){reason="autonomous entry interrupted";return false;}
    if(!native_health(true))return false;
    {Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}const bool l=mechanism_hw.write_lift({});const bool t=mechanism_hw.write_toggle(0);if(!l||!t){reason="autonomous entry mechanism zero unconfirmed";return false;}}
    {Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return false;}if(!auton_mode()||!emergency_clear()||faulted.load()||stop_pending.load()){reason="autonomous entry interrupted";return false;}low_power_started=pros::millis();owner=Owner::autonomous;reason="running";}
    if(low)telemetry::printf("SUPERVISED LOW POWER: faults 2 on P2/P3 retained; cap=30; no full-power clearance\n");
    {Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return false;}auton_mechanism_session=autonomous_mechanisms_qualified&&mechanism_controller.begin(mechanisms::Mode::autonomous,pros::millis());}
    return true;
}
// Lift-only V7 or bounded unloaded Pinnacle approach. Shared V7 lift loop.
// Combined mode owns drivetrain and claw only for the recorded scoring approach.
// No toggle commands, no competition mechanism qualification asserted.
static void run_lift_timing_test_impl(const PinnacleRoute* selected_route, bool stationary_preload=false, double preload_clearance=0, double preload_score=0, bool school_preload=false){
    if constexpr(robot::pinnacle::config::calibration_only)return;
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
        telemetry::printf("PINNACLE BLOCK: invalid route parameters in src/autons.cpp\n");
        return;
    }
    const double clearance=combined?route.lift_clearance_deg:stationary_preload?preload_clearance:287.84, score=school_preload?preload_score:combined?0.0:stationary_preload?preload_score:80.77;
    // The selected school preload supports real Timed Run and official field autonomous.
    // The stationary diagnostic stays non-field; neither path may emulate autonomous from driver.
    const auto test_mode_ok=[&](){return auton_mode()&&(!(stationary_preload||school_preload)||(!standalone_calibration.load()&&(school_preload||!pros::competition::is_field_control())));};
    if(stationary_preload&&(!test_mode_ok()||combined||!std::isfinite(clearance)||!std::isfinite(score)||score<config::lower_stop_deg||clearance<=score||clearance>330.0)){
        telemetry::printf("PRELOAD STATIONARY BLOCK: mode or targets; supervised non-field test only\n");return;
    }
    if(school_preload&&(!test_mode_ok()||!combined||!std::isfinite(score)||score<config::min_deg||score>=clearance||clearance>330.0)){telemetry::printf("SCHOOL PRELOAD BLOCK: real autonomous mode/targets required\n");return;}
    const double upper_guard=school_preload?340.0:combined?400.0:340.0; // bounded test envelope, NOT a full travel limit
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
            telemetry::printf("LIFT HEALTH: device/config mismatch\n");return false;
        }
        for(int port:{13,14,15}){
            errno=0;const auto raw_bits=pros::c::motor_get_faults(port);
            const bool fault_valid=!errno&&raw_bits!=unsigned(PROS_ERR);
            const auto bits=fault_valid?raw_bits:last_bits[port];
            // The shared mechanism health guard above owns fault policy.
            // This second read is for the experiment log only.
            errno=0;const auto t=pros::c::motor_get_temperature(port);
            if(errno||!std::isfinite(t)||t<0){
                telemetry::printf("LIFT OPTIONAL TEMPERATURE READ INVALID port=%d\n",port);
            }else if(t>=50){
                telemetry::printf("LIFT HEALTH: temperature port=%d value=%.2f\n",port,t);return false;
            }
            errno=0;const auto ma=pros::c::motor_get_current_draw(port);
            if(errno||ma<0){high_current[port]=false;continue;}
            if(capture||last_bits[port]!=bits){
                telemetry::printf("LIFT MOTOR port=%d faults=%lu current_ma=%ld temp_c=%.1f\n",port,(unsigned long)bits,(long)ma,t);
                last_bits[port]=bits;
            }
            const unsigned now=pros::millis();
            if(ma>2000){
                if(!high_current[port]){high_current[port]=true;high_since[port]=now;}
                if(now-high_since[port]>=200u){
                    telemetry::printf("LIFT %s: sustained current port=%d value=%ld\n",combined?"WARNING":"HEALTH",port,(long)ma);
                    if(!combined&&!stationary_preload)return false;
                    high_since[port]=now;
                }
            }else high_current[port]=false;
        }
        return true;
    };
    if(school_preload)telemetry::printf("SCHOOL PRELOAD EXEC V2: normal autonomous, no homing, school route requires physical validation\n");
    else if(combined)telemetry::printf("PINNACLE V8 READABLE ROUTE (UNCHANGED DEFAULTS): EMPTY OPEN FIELD ONLY, no goal or preload; final heading warning only; lower to 0.00 then open claw; position and lift checks; A/disable stops.\n");
    else if(stationary_preload)telemetry::printf("PRELOAD STATIONARY V9: EMPTY LIFT FIRST; same physical startup zero; no homing; drive stays zero; close, raise, lower, open. A/disable stops. Not field-qualified.\n");
    else telemetry::printf("LIFT TEST V9: AUTO START. OVERCURRENT FLAG LOGGED; SUPERVISED LOAD GUARDS RETAINED. No Y. Empty lift, home, clear 0..340 P16 deg. Disable or A to abort. No drive/claw.\n");
    
    LiftControl test(diagnostic_tolerance_deg);
    unsigned started=0,phase_started=0;
    bool velocity_mode=false;
    bool lift_enabled=true;
    {
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return;}
        if(!ready||!mechanisms_ready.load()||faulted||!test_mode_ok()||!emergency_clear()){telemetry::printf("LIFT TEST BLOCK: mode, mechanism startup or fault\n");return;}
        revoke("lift test transition",false);drain_native();
        bool zero_ok=false;{Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return;}zero_ok=raw_zero();}
        if(!zero_ok||faulted){telemetry::printf("LIFT TEST BLOCK: drive zero failed\n");return;}
        Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return;}
        const bool lz=mechanism_hw.write_lift({});const bool tz=mechanism_hw.write_toggle(0);
        if(!lz||!tz){telemetry::printf("LIFT TEST BLOCK: mechanism zero unconfirmed\n");return;}
        const double p=mechanism_hw.lift_position();
        started=phase_started=pros::millis();
        if(!healthy_lift(true)){
            telemetry::printf("LIFT TEST BLOCK: health\n");return;
        }
        cap_mv=(combined||p14_baseline_driver_fault)?6000:config::voltage_cap;
        velocity_mode=!combined&&!p14_baseline_driver_fault;
        if(combined&&(!sensors_healthy()||!native_health(true,!school_preload,school_preload))){telemetry::printf("PINNACLE BLOCK: drive health\n");return;}
        if(lift_enabled){
            // Current preload uses the existing startup-zero P16 coordinate.
            // No homing move, no re-zero, and no requirement to return to zero.
            const bool reference_ok=(stationary_preload||school_preload)
                ? std::isfinite(p)&&p>=config::min_deg-config::tolerance_deg&&p<=upper_guard&&test.adopt_existing_reference(p,started)
                : test.establish_home(p,started);
            if(!reference_ok){telemetry::printf("LIFT TEST BLOCK: %s p=%.2f\n",(stationary_preload||school_preload)?"reference/travel envelope":"home",p);return;}
            if(stationary_preload||school_preload)telemetry::printf("PRELOAD REFERENCE: existing startup-zero P16 p=%.2f; NO HOMING OR RESET\n",p);
        }
        if((combined||stationary_preload)&&(!test_mode_ok()||!emergency_clear()||!mechanism_controller.pinnacle_claw(false))){
            telemetry::printf("PINNACLE BLOCK: close rejected\n");return;
        }
        if(lift_enabled&&!test.target(school_preload?clearance:combined?0.0:clearance,move_timeout,Finish::hold,true,p,started)){
            telemetry::printf("LIFT TEST BLOCK: target p=%.2f\n",p);return;
        }
        lift_test_started=started;lift_test_beat=started;
        {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return;}low_power=false;pinnacle_active=combined;school_preload_active=school_preload;owner=combined?Owner::autonomous:Owner::lift_test;reason=combined?"pinnacle running":"lift test running";}
    }
    enum class Phase{raise=0,hold=1,lower=2,final_hold=3,straight=4,turn=5,curve=8,final_arc=9,align_raise=10,raise_wait=11,align_goal=12};Phase phase=combined?Phase::straight:Phase::raise;
    // Same target data for motion commands AND arrival gates; edit src/autons.cpp only.
    const float sx=route.clearance_drive.x,sy=route.clearance_drive.y,turn_h=route.initial_turn.heading;
    const float bx=route.transit_drive.x,by=route.transit_drive.y,bh=route.lift_alignment.heading;
    const float gx=route.scoring_drive.x,gy=route.scoring_drive.y,gh=route.goal_alignment.heading;
    const double position_tol=school_preload?1.5:1.0,heading_tol=school_preload?5.0:4.0; // final scoring only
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
        if(!autonomous_allowed()||!pinnacle_active.load()||!test_mode_ok())return false;
        phase=next;drive_started=pros::millis();
        switch(next){
        case Phase::straight:drive_timeout=route.clearance_drive.timeout_ms;chassis.moveToPoint(sx,sy,drive_timeout,{.maxSpeed=route.clearance_drive.max_speed});break;
        case Phase::turn:drive_timeout=route.initial_turn.timeout_ms;chassis.turnToHeading(turn_h,drive_timeout,{.maxSpeed=route.initial_turn.max_speed});break;
        case Phase::curve:drive_timeout=route.transit_drive.timeout_ms;chassis.moveToPoint(bx,by,drive_timeout,{.maxSpeed=route.transit_drive.max_speed});break;
        case Phase::align_raise:drive_timeout=route.lift_alignment.timeout_ms;chassis.turnToHeading(bh,drive_timeout,{.maxSpeed=route.lift_alignment.max_speed});break;
        case Phase::align_goal:drive_timeout=route.goal_alignment.timeout_ms;chassis.turnToHeading(gh,drive_timeout,{.maxSpeed=route.goal_alignment.max_speed});break;
        case Phase::final_arc:drive_timeout=route.scoring_drive.timeout_ms;if(school_preload)chassis.moveToPose(gx,gy,gh,drive_timeout,{.lead=.6f,.maxSpeed=route.scoring_drive.max_speed});else chassis.moveToPoint(gx,gy,drive_timeout,{.maxSpeed=route.scoring_drive.max_speed});break;
        default:return false;
        }
        telemetry::printf("PINNACLE STAGE %d ms=%u\n",(int)next,(unsigned)(pros::millis()-started));return true;
    };
    unsigned hold_start=0,last_log=started-50,last_feedback_log=started-200,first_band=0;bool band_seen=false;
    double peak=0,minimum=clearance,hold_min=clearance,hold_max=clearance;
    const char* failure=nullptr;bool complete=false;
    double integral_mv=0.0, previous_error=0.0;
    unsigned previous_update=started;
    telemetry::printf("LIFT TEST START clearance=%.2f score=%.2f cap_mv=%d kp=%.2f ki=%.2f tolerance=%.2f settle_ms=%u\n",clearance,score,cap_mv,config::kp,ki_mv_per_deg_s,diagnostic_tolerance_deg,(unsigned)config::settle_ms);
    telemetry::printf("LIFT CONTROL mode=%s\n",velocity_mode?"driver velocity":"reduced voltage PI");
    if(combined){chassis.setPose(0,0,0);if(school_preload){phase=Phase::raise_wait;phase_started=pros::millis();}else if(!start_drive(Phase::straight))failure="initial drive rejected";}
    while(!failure&&!complete){
        const auto now=pros::millis(); double p=0;LiftStatus st{};int mv=0;int rpm=0;
        {
            Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return;}
            if(owner!=(combined?Owner::autonomous:Owner::lift_test)||faulted||!test_mode_ok()||!emergency_clear()||now-started>=(combined?pinnacle_deadline_ms:lift_test_deadline_ms)){failure="owner/mode/A/deadline";}
            else {
                Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return;}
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
                        if(!test_mode_ok()||!emergency_clear()||!mechanism_hw.write_lift({rpm!=0,rpm}))failure="lift write/mode/A";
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
                        if(!test_mode_ok()||!emergency_clear()||!mechanism_hw.write_lift({false,mv}))failure="lift write/mode/A";
                    }
                }
                if(failure){
                    if(!mechanism_hw.write_lift({}))failure="lift stop write";
                }
            }
            if(!failure)lift_test_beat=pros::millis();
        }
        if(failure)break;
        if(now-last_log>=50u){last_log=now;if(combined){const auto q=chassis.getPose();telemetry::printf("PINNACLE POSE ms=%u stage=%d x=%.3f y=%.3f h=%.2f lift=%.2f target=%.2f settled=%d mv=%d drive_l=%d drive_r=%d\n",(unsigned)(now-started),(int)phase,q.x,q.y,q.theta,p,st.target,(int)st.settled,mv,left_command.load(),right_command.load());}else telemetry::printf("LIFT SAMPLE ms=%u phase=%d target=%.2f pos=%.2f mv=%d rpm=%d i_mv=%.1f settled=%d\n",(unsigned)(now-started),(int)phase,st.target,p,mv,rpm,integral_mv,(int)st.settled);}
        if(combined){
            const bool driving=phase==Phase::straight||phase==Phase::turn||phase==Phase::curve||phase==Phase::final_arc||phase==Phase::align_raise||phase==Phase::align_goal;
            if(driving&&now-last_feedback_log>=200u){
                last_feedback_log=now;
                const auto v7=hw::vertical.get_position();
                const auto v5=hw::horizontal.get_position();
                const double l6=hw::left.get_actual_velocity(0),l4=hw::left.get_actual_velocity(1);
                const double r3=hw::right.get_actual_velocity(0),r2=hw::right.get_actual_velocity(1);
                telemetry::printf("PINNACLE FEEDBACK ms=%u stage=%d p7_cdeg=%ld p5_cdeg=%ld rpm6=%.1f rpm4=%.1f rpm3=%.1f rpm2=%.1f\n",(unsigned)(now-started),(int)phase,(long)v7,(long)v5,l6,l4,r3,r2);
            }
            // Stop rather than advancing after an unqualified movement or lift fault.
            if(driving){
                if((school_preload||phase==Phase::align_goal||phase==Phase::final_arc)&&p<clearance-8.0){failure="clearance lost";break;}
                if(now-drive_started>drive_timeout+150u&&chassis.isInMotion()){
                    chassis.cancelAllMotions();failure="native drive watchdog";
                }
                if(!failure&&now-drive_started>=100u&&!chassis.isInMotion()){
                    const auto q=chassis.getPose();
                    telemetry::printf("PINNACLE DRIVE EXIT stage=%d elapsed_ms=%u x=%.3f y=%.3f h=%.2f\n",(int)phase,(unsigned)(now-drive_started),q.x,q.y,q.theta);
                    switch(phase){
                    case Phase::straight:
                        if(!arrived(sx,sy,0,true,false,!school_preload))failure="straight pose";
                        else if(!start_drive(Phase::turn))failure="turn rejected";
                        break;
                    case Phase::turn:
                        if(!arrived(sx,sy,turn_h,false,true,true))failure="initial heading";
                        else if(school_preload){
                            if(!st.settled||std::abs(p-clearance)>diagnostic_tolerance_deg)failure="approach clearance";else if(!start_drive(Phase::final_arc))failure="final approach rejected";
                        }else if(!start_drive(Phase::curve))failure="transit rejected";
                        break;
                    case Phase::curve:
                        if(!arrived(bx,by,bh,true,false,true))failure="transit pose";
                        else if(!start_drive(Phase::align_raise))failure="raise alignment rejected";
                        break;
                    case Phase::align_raise:
                        if(!arrived(bx,by,bh,true,true,true))failure="raise pose";
                        else if(!test.target(clearance,move_timeout,Finish::hold,true,p,now))failure="raise rejected";
                        else{phase=Phase::raise_wait;phase_started=now;integral_mv=0;previous_error=0;previous_update=now;telemetry::printf("PINNACLE RAISE\n");}
                        break;
                    case Phase::align_goal:
                        if(!arrived(bx,by,gh,true,true,true)||!st.settled||std::abs(p-clearance)>diagnostic_tolerance_deg)failure="approach alignment or clearance";
                        else if(!start_drive(Phase::final_arc))failure="final approach rejected";
                        break;
                    case Phase::final_arc:
                        if(!arrived(gx,gy,gh,true,school_preload,false))failure="final position/heading";
                        else if(!arrived(gx,gy,gh,false,true,false)){
                            ++route_warnings;
                            telemetry::printf("PINNACLE WARNING final heading error=%.2f; continuing unloaded lift test\n",std::abs(std::remainder(double(q.theta-gh),360.0)));
                        }
                        if(failure)break;
                        if(!test.target(score,move_timeout,Finish::hold,true,p,now))failure="lower target rejected";
                        else{phase=Phase::lower;phase_started=now;integral_mv=0;previous_error=0;previous_update=now;minimum=p;telemetry::printf("PINNACLE LOWER to %.2f; open claw after settle\n",score);}
                        break;
                    default:break;
                    }
                }
            }else if(phase==Phase::raise_wait){
                if(st.settled&&st.result==LiftResult::reached&&std::abs(p-clearance)<=diagnostic_tolerance_deg){
                    if(school_preload){if(!start_drive(Phase::final_arc))failure="school approach rejected";}else if(!start_drive(Phase::align_goal))failure="goal alignment rejected";
                }
            }else if(phase==Phase::lower){
                minimum=std::min(minimum,p);
                if(st.settled&&st.result==LiftResult::reached){
                    telemetry::printf("PINNACLE LOWER READY ms=%u p=%.2f minimum=%.2f; awaiting claw release\n",(unsigned)(now-phase_started),p,minimum);
                    phase=Phase::final_hold;hold_start=now;
                }
            }else if(phase==Phase::final_hold){
                if(now-hold_start>=200u){
                    if(!st.settled)failure="lower hold drift";
                    else {
                        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return;}
                        Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return;}
                        const double release_p=mechanism_hw.lift_position();
                        if(!autonomous_allowed()||!pinnacle_active.load()||!test_mode_ok()||!emergency_clear()||
                           pros::millis()-started>=pinnacle_deadline_ms)failure="final claw mode/A/deadline";
                        else if(!std::isfinite(release_p)||std::abs(release_p-score)>diagnostic_tolerance_deg||
                                chassis.isInMotion()||!arrived(gx,gy,gh,true,school_preload,false))failure="final position or lift drift";
                        else if(!mechanism_controller.pinnacle_claw(true))failure="claw open rejected";
                        else {
                            telemetry::printf("PINNACLE CLAW OPEN ms=%u lift=%.2f\n",(unsigned)(pros::millis()-started),release_p);
                            complete=true;
                        }
                    }
                }
            }
        }else if(phase==Phase::raise||phase==Phase::lower){
            if(!band_seen&&std::abs(p-st.target)<=diagnostic_tolerance_deg){first_band=now-phase_started;band_seen=true;}
            if(phase==Phase::raise)peak=std::max(peak,p);else minimum=std::min(minimum,p);
            if(st.settled&&st.result==LiftResult::reached){
                telemetry::printf("LIFT RESULT %s first_band_ms=%u settled_ms=%u pos=%.2f error=%.2f extreme=%.2f\n",phase==Phase::raise?"RAISE":"LOWER",first_band,(unsigned)(now-phase_started),p,st.target-p,phase==Phase::raise?peak:minimum);
                hold_start=now;
                if(phase==Phase::raise){phase=Phase::hold;hold_min=hold_max=p;}
                else phase=Phase::final_hold;
            }
        }else if(phase==Phase::hold){
            hold_min=std::min(hold_min,p);hold_max=std::max(hold_max,p);
            if(now-hold_start>=hold_ms){
                telemetry::printf("LIFT HOLD min=%.2f max=%.2f settled=%d\n",hold_min,hold_max,(int)st.settled);
                if(!st.settled||hold_min<clearance-5||hold_max>clearance+5){failure="hold drift";}
                else if(!test.target(score,move_timeout,Finish::hold,true,p,now))failure="lower target rejected";
                else{phase=Phase::lower;phase_started=now;band_seen=false;first_band=0;minimum=p;integral_mv=0.0;previous_error=0.0;previous_update=now;}
            }
        }else if(now-hold_start>=500u){
            if(!st.settled)failure="final hold drift";
            else if(stationary_preload){
                Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return;}
                Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return;}
                const double release_p=mechanism_hw.lift_position();
                if(owner!=Owner::lift_test||faulted||!test_mode_ok()||!emergency_clear()||pros::millis()-started>=lift_test_deadline_ms)failure="stationary release mode/A/deadline";
                else if(!std::isfinite(release_p)||std::abs(release_p-score)>diagnostic_tolerance_deg||left_command.load()!=0||right_command.load()!=0||chassis.isInMotion())failure="stationary release lift/drive state";
                else if(!mechanism_controller.pinnacle_claw(true))failure="stationary claw open rejected";
                else{telemetry::printf("PRELOAD STATIONARY CLAW OPEN ms=%u lift=%.2f target=%.2f\n",(unsigned)(pros::millis()-started),release_p,score);complete=true;}
            }else complete=true;
        }
        pros::delay(10);
    }
    {
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return;}
        bool stopped=false;{Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return;}stopped=mechanism_hw.write_lift({});}
        if(!stopped){failure="lift stop write";complete=false;}
        if(combined&&failure){
            telemetry::printf("PINNACLE STOP DETAIL stage=%d route_reason=%s runtime_reason=%s elapsed_ms=%u\n",(int)phase,failure,reason.load(),(unsigned)(pros::millis()-started));
        }
        revoke(failure?failure:combined?"pinnacle approach complete":"lift test complete",failure!=nullptr);
        if(combined)drain_native();
    }
    if(combined)telemetry::printf("PINNACLE TRACE %s warnings=%u lift_available=%d reason=%s (not scoring qualification)\n",complete&&!failure?"COMPLETE":"STOPPED",route_warnings,(int)lift_enabled,failure?failure:"complete");
    else if(stationary_preload)telemetry::printf("PRELOAD STATIONARY %s reason=%s\n",complete&&!failure?"PASS":"FAIL",failure?failure:"complete");
    else telemetry::printf("LIFT TEST %s reason=%s\n",complete&&!failure?"PASS":"FAIL",failure?failure:"complete");
    
}
void run_lift_timing_test(){run_lift_timing_test_impl(nullptr);}
void run_stationary_preload_test(double clearance_deg,double score_deg){run_lift_timing_test_impl(nullptr,true,clearance_deg,score_deg);}
void run_school_preload(const PinnacleRoute& route,double score_deg){run_lift_timing_test_impl(&route,false,0,score_deg,true);}
void run_pinnacle(const PinnacleRoute& route){run_lift_timing_test_impl(&route);}
void finish_autonomous(){Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return;}revoke("routine finished",false);drain_native();}
bool autonomous_allowed(){return !pinnacle::config::calibration_only&&owner==Owner::autonomous&&auton_mode()&&!faulted;}
bool begin_driver(){
    const char* pending_health=driver_health_recovery_pending()?reason.load():nullptr;
    Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
    if(!ready||!driver_mode()){telemetry::printf("DRIVER BLOCK startup/mode: %s\n",reason.load());return false;}
    const bool previous_latch=faulted.load();
    revoke("transition",false);drain_native();
    if(stop_pending.load()){faulted=true;reason="driver entry stop pending";return false;}
    // An autonomous latch is not itself a reason to deny driver control.
    // Confirm the previous owner has stopped its mechanism outputs before rearming.
    {Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        const bool lift_zero=mechanism_hw.write_lift({});
        const bool toggle_zero=mechanism_hw.write_toggle(0);
        if(!lift_zero||!toggle_zero){faulted=true;stop_pending=true;reason="driver entry mechanism zero unconfirmed";return false;}
    }
    if(!driver_health_ready(pending_health!=nullptr)){faulted=true;return false;} // health failure is visible; no powered owner is granted
    Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return false;}
    // Fresh driver-mode entry after draining native motion and confirming zero/brake.
    if(!driver_mode()||!raw_zero()){
        raw_zero();faulted=true;reason="driver entry zero/brake/mode";return false;
    }
    if(pending_health&&!health_recovery_neutral()){faulted=true;reason=pending_health;return false;}
    if(previous_latch)telemetry::printf("DRIVER WARNING: previous runtime latch; fresh driver entry after verified zero/brake writes; neutral rearm required\n");
    driver_read_hold=false;faulted=false;driver_beat=pros::millis();owner=Owner::driver;reason="driver";continuity::ledger.resolve_global(pros::millis());return true;
}
bool driver_recovery_pending(){
    return ready&&driver_mode()&&faulted.load()&&continuity::recoverable(reason.load(),owner==Owner::driver,owner==Owner::none);
}
bool driver_health_recovery_pending(){
    if(!driver_mode()||!faulted.load())return false;
    const char* why=reason.load();
    return std::strcmp(why,"motor protective fault")==0||std::strcmp(why,"motor communication")==0||
        std::strcmp(why,"motor temperature read")==0||std::strcmp(why,"motor current read")==0||
        std::strcmp(why,"motor temperature")==0||std::strcmp(why,"motor current")==0;
}
// Stationary driver service for a blocked drivetrain, including field driver.
// The drive owner remains none and every tick confirms all four drive outputs
// are zero. No autonomous authority or electrical/temperature bypass.
bool stationary_mechanism_tick(mechanisms::DriverInput in,bool allowed,bool neutral){
    Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
    if(!ready||!driver_mode()||owner!=Owner::none||!driver_health_recovery_pending()||stop_pending.load()||!mechanisms_ready.load())return false;
    {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}if(!raw_zero())return false;}
    Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
    toggle_auto::cancel();in.automatic_toggle=0;
    if(!allowed||!emergency_clear()||!driver_mode()){
        stationary_mechanism_active=false;driver_mechanism_session=false;mechanism_controller.stop();
        const bool l=mechanism_hw.write_lift({}),t=mechanism_hw.write_toggle(0);record_toggle_command(t?0:999);
        if(!l||!t){stop_pending=true;reason="zero unconfirmed";return false;}return true;
    }
    if(!driver_mechanism_session){
        if(!neutral)return true;
        if(!mechanism_controller.begin(mechanisms::Mode::driver,pros::millis()))return false;
        driver_mechanism_session=true;stationary_mechanism_active=true;return true;
    }
    stationary_mechanism_active=true;
    if(!mechanism_controller.driver_tick(in,pros::millis())){
        stationary_mechanism_active=false;driver_mechanism_session=false;mechanism_controller.stop();
        const bool l=mechanism_hw.write_lift({}),t=mechanism_hw.write_toggle(0);
        if(!l||!t){stop_pending=true;reason="zero unconfirmed";}
        record_toggle_command(t?0:999);return false;
    }
    record_toggle_command(in.b==in.x?0:in.b?mechanisms::config::toggle_power:-mechanisms::config::toggle_power);
    return true;
}
bool driver_telemetry_paused(){return driver_read_hold.load();}
bool resume_driver_telemetry(bool neutral){
    if(!neutral||!driver_read_hold.load())return false;
    Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
    if(owner!=Owner::driver||faulted||stop_pending.load()||!driver_mode()||!emergency_clear()||!driver_health_ready(true))return false;
    Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}
    if(!raw_zero()||!driver_mode()||!emergency_clear()||owner!=Owner::driver||faulted)return false;
    driver_read_hold=false;reason="driver";continuity::ledger.resolve(continuity::Code::drive_read,pros::millis());continuity::ledger.recovery(continuity::Code::drive_read,true);
    return true;
}
bool driver_mechanisms_available(){return mechanisms_ready.load();}
bool driver_feedback_available(){return drive_feedback_ready.load();}
// Existing verified-zero driver recovery also handles resolved current health; mode/safety revocations remain denied.
// Called by the driver loop; no nonzero command until neutral rearm.
bool recover_driver_output(){
    Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
    if(!ready||!driver_mode()||!faulted.load()||stop_pending.load()||!health_recovery_neutral())return false;
    const char* why=reason.load();
    if(!continuity::recoverable(why,owner==Owner::driver,owner==Owner::none))return false;
    const auto recovery_id=std::strcmp(why,"driver heartbeat")==0?continuity::Code::heartbeat:std::strcmp(why,"driver write")==0?continuity::Code::drive_write:std::strcmp(why,"brake write")==0?continuity::Code::brake_write:continuity::Code::drive_read;
    struct RecoveryEvidence{continuity::Code id;bool accepted=false;~RecoveryEvidence(){continuity::ledger.recovery(id,accepted);}} evidence{recovery_id};
    const auto eligible=[](){return (owner==Owner::driver||owner==Owner::none)&&driver_mode()&&emergency_clear()&&pros::millis()-driver_beat.load()<=100u;};
    bool zero=false;
    for(unsigned attempt=0;attempt<3&&eligible();++attempt){
        {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}zero=raw_zero();}
        if(zero)break;
        pros::delay(10);
    }
    if(!zero||!eligible())return false;
    {Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        const bool lift_zero=mechanism_hw.write_lift({});
        const bool toggle_zero=mechanism_hw.write_toggle(0);
        stationary_mechanism_active=false;mechanism_controller.stop();driver_mechanism_session=false;
        record_toggle_command(toggle_zero?0:999);
        if(!lift_zero||!toggle_zero)return false;
    }
    if(!driver_health_ready(true))return false;
    {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}
        if(!eligible()||!raw_zero()||!eligible()||!health_recovery_neutral())return false;
        stop_pending=false;faulted=false;owner=Owner::driver;driver_beat=pros::millis();reason="driver";
    }
    evidence.accepted=true;continuity::ledger.resolve_global(pros::millis());
    motion_log::publish_recovery("zero/brake ACK; neutral required");
    telemetry::printf("DRIVER RECOVERY: zero and brake confirmed; neutral rearm required\n");return true;
}
void driver_heartbeat(){driver_beat=pros::millis();}
bool driver_output(commissioning::DriveOutput out,bool coast){
    Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return false;}
    if(robot::motor_health::drive_fault_active()){owner=Owner::none;faulted=true;reason="motor protective fault";raw_zero();return false;}
    if(owner!=Owner::driver||!driver_mode()||faulted){raw_zero();return false;}
    if(driver_read_hold.load()){return raw_zero();}
    const auto mode=out.active&&coast?pros::MotorBrake::coast:pros::MotorBrake::brake;
    if(!driver_brake_known||driver_brake_mode!=mode){
        const bool lb=checked_write([&]{return hw::left.pros::MotorGroup::set_brake_mode_all(mode);});
        const bool rb=checked_write([&]{return hw::right.pros::MotorGroup::set_brake_mode_all(mode);});
        if(!lb||!rb){owner=Owner::none;faulted=true;reason="brake write";continuity::ledger.note(continuity::Code::brake_write,pros::millis(),continuity::Effect::global);raw_zero();return false;}
        driver_brake_mode=mode;driver_brake_known=true;
    }
    if(!driver_mode()){raw_zero();return false;}
    const bool l=checked_write([&]{return hw::left.pros::MotorGroup::move_voltage(out.active?out.left:0);});
    motor_health::command(6,-(out.active?out.left:0),1,pros::millis(),l);motor_health::command(4,out.active?out.left:0,1,pros::millis(),l);
    if(motor_health::drive_fault_active()){owner=Owner::none;faulted=true;reason="motor protective fault";}
    if(!l||!driver_mode()||owner!=Owner::driver||faulted){if(!l){owner=Owner::none;faulted=true;reason="driver write";continuity::ledger.note(continuity::Code::drive_write,pros::millis(),continuity::Effect::global);}raw_zero();return false;}
    const bool r=checked_write([&]{return hw::right.pros::MotorGroup::move_voltage(out.active?out.right:0);});
    motor_health::command(3,-(out.active?out.right:0),1,pros::millis(),r);motor_health::command(2,out.active?out.right:0,1,pros::millis(),r);
    if(motor_health::drive_fault_active()){owner=Owner::none;faulted=true;reason="motor protective fault";}
    if(!r||!driver_mode()||owner!=Owner::driver||faulted){if(!r){owner=Owner::none;faulted=true;reason="driver write";continuity::ledger.note(continuity::Code::drive_write,pros::millis(),continuity::Effect::global);}raw_zero();return false;}return true;
}
bool driver_mechanisms(mechanisms::DriverInput in,bool allowed,bool neutral){
    Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return false;}
    in.automatic_toggle=toggle_auto::driverCommand(pros::millis(),allowed&&owner==Owner::driver&&driver_mode()&&!faulted&&!pinnacle::config::calibration_only,pros::competition::is_autonomous(),in.b||in.x);
    if(!mechanisms_ready.load())return false;
    if(!allowed||driver_read_hold.load()||owner!=Owner::driver||faulted||!driver_mode()){
        bool ok;
        if(driver_mechanism_session){driver_mechanism_session=false;ok=mechanism_controller.stop();}
        else {const bool l=mechanism_hw.write_lift({});const bool t=mechanism_hw.write_toggle(0);ok=l&&t;}
        record_toggle_command(ok?0:999);return ok;
    }
    if(!driver_mechanism_session){
        if(!neutral)return true;
        if(!mechanism_controller.begin(mechanisms::Mode::driver,pros::millis())){record_toggle_command(999);return false;}
        driver_mechanism_session=true;record_toggle_command(0);return true;
    }
    const bool ok=mechanism_controller.driver_tick(in,pros::millis());
    record_toggle_command(ok?(in.b||in.x?(in.b==in.x?0:(in.b?mechanisms::config::toggle_power:-mechanisms::config::toggle_power)):in.automatic_toggle):999);
    return ok;
}
bool quarantine_driver_mechanisms(){
    Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return false;}
    const bool claw_known=mechanism_controller.status().claw_known;
    driver_mechanism_session=false;
    mechanisms_ready=false; // Quarantine pending a verified safe recovery or deliberate home check.
    mechanism_controller.stop();
    // Controller fault state may be latched even after a successful stop.
    // Check the actual zero-write results independently, including both outputs.
    const bool lift_zero=mechanism_hw.write_lift({});
    const bool toggle_zero=mechanism_hw.write_toggle(0);
    record_toggle_command(toggle_zero?0:999);
    if(!lift_zero||!toggle_zero){owner=Owner::none;faulted=true;stop_pending=true;reason="zero unconfirmed";continuity::ledger.note(continuity::Code::zero_unconfirmed,pros::millis(),continuity::Effect::global);}
    continuity::ledger.note(continuity::Code::mechanism_quarantine,pros::millis(),continuity::Effect::degraded);
    const auto status=mechanism_controller.status();
    driver_mechanism_retryable=!status.fault&&status.lift.mode!=mechanisms::LiftMode::fault;
    isolated_toggle_authorized=claw_known&&lift_zero&&toggle_zero;
    return lift_zero&&toggle_zero;
}
bool retry_driver_mechanisms(){
    Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return false;}
    if(!driver_mechanism_retryable||owner!=Owner::driver||faulted||stop_pending||!driver_mode()||!emergency_clear())return false;
    const auto status=mechanism_controller.status();
    if(status.fault||status.lift.mode==mechanisms::LiftMode::fault||!status.claw_known){driver_mechanism_retryable=false;return false;}
    if(!mechanism_hw.healthy()||!std::isfinite(mechanism_hw.lift_position()))return false;
    const bool l=mechanism_hw.write_lift({}),t=mechanism_hw.write_toggle(0);
    if(!l||!t){owner=Owner::none;faulted=true;stop_pending=true;reason="zero unconfirmed";return false;}
    driver_mechanism_session=false;driver_mechanism_retryable=false;isolated_toggle_authorized=false;isolated_toggle_failed=false;
    mechanisms_ready=true;record_toggle_command(0);
    continuity::ledger.resolve(continuity::Code::mechanism_quarantine,pros::millis());
    telemetry::printf("DRIVER MECHANISMS: fresh health/zero verified; neutral session restored\n");return true;
}
bool driver_isolated_toggle(mechanisms::DriverInput in,bool allowed){
    Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
    toggle_auto::cancel(); // never restart automatic color control in a quarantined session
    const bool lift_zero=mechanism_hw.write_lift({});
    if(!lift_zero){owner=Owner::none;faulted=true;stop_pending=true;reason="zero unconfirmed";return false;}
    const bool authorized=allowed&&isolated_toggle_authorized&&!isolated_toggle_failed&&!motor_health::active(19)&&owner==Owner::driver&&!faulted&&!driver_read_hold.load()&&driver_mode()&&emergency_clear();
    const int command=authorized&&(in.b!=in.x)?(in.b?mechanisms::config::toggle_power:-mechanisms::config::toggle_power):0;
    if(mechanism_hw.write_toggle(command)){
        // A neutral release and acknowledged zero clear a local failed-command
        // latch; next nonzero write still requires fresh Toggle hardware health.
        if(!command&&!in.b&&!in.x&&!motor_health::active(19))isolated_toggle_failed=false;
        record_toggle_command(command);return true;
    }
    isolated_toggle_failed=true;record_toggle_command(999);
    const bool zero=mechanism_hw.write_toggle(0);if(!zero){owner=Owner::none;faulted=true;stop_pending=true;reason="zero unconfirmed";}return zero;
}
bool lift_to(double d,unsigned timeout,mechanisms::Finish finish){Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return false;}return autonomous_allowed()&&auton_mechanism_session&&mechanism_controller.auton_target(d,timeout,finish,pros::millis());}
bool claw(bool open){Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return false;}return autonomous_allowed()&&auton_mechanism_session&&mechanism_controller.auton_claw(open);}
bool toggle_for(unsigned duration){Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return false;}return autonomous_allowed()&&auton_mechanism_session&&mechanism_controller.auton_toggle(duration,pros::millis());}
int native_command(bool right){return right?right_command.load():left_command.load();}
const char* stop_reason(){return reason.load();}
// Called synchronously by the persistent competition service, never by a second task.
bool run_standalone_calibration(void (*routine)()){
    if constexpr(pinnacle::config::calibration_only)return false;
    if(!routine||!ready||faulted||owner.load()!=Owner::none||!standalone_driver_mode()||!emergency_clear()){
        telemetry::printf("CALIBRATION PRACTICE BLOCK: not ready, fault, mode, ownership or A/controller\n");return false;
    }
    standalone_calibration=true;
    { struct Reset {~Reset(){standalone_calibration=false;}} reset; routine(); }
    const bool ok=ready&&!faulted&&owner.load()==Owner::none&&standalone_driver_mode()&&emergency_clear()&&
        std::strcmp(reason.load(),"pinnacle commands complete")==0;
    if(!ok)telemetry::printf("CALIBRATION HANDOFF BLOCK reason=%s\n",reason.load());
    return ok;
}
}

// New command adapter shares the existing owners/mutexes/monitor. It creates no
// task and never calls the unqualified generic autonomous mechanism helpers.
namespace robot::auton {
namespace {
// Local Mode 7 zero-target support. Apply only AFTER the original lift
// service has accepted the sample; it cannot override its travel/fault limits.
struct SecondScoreHomeHold {
    bool supporting=false;
    int apply(bool enabled,double target,double position,int normal_mv) {
        if(!enabled||target!=0.0||!std::isfinite(position)||position < -mechanisms::config::tolerance_deg){
            supporting=false;return normal_mv;
        }
        // Engage before crossing zero; hysteresis prevents a rapid toggle at
        // one threshold. Only positive-up support, well below the 6000 mV cap.
        if(position<=1.25)supporting=true;
        else if(position>=2.5)supporting=false;
        if(!supporting)return normal_mv;
        const int support=static_cast<int>(std::clamp(1000.0+400.0*(1.25-position),1000.0,1800.0));
        return std::max(normal_mv,support);
    }
};
class NativePort final : public Port {
    V8LiftService lift_{autons::pinnacle_optimization_mode()};
    SecondScoreHomeHold home_hold_{};
    bool second_score_home_hold_=false;
    const unsigned deadline_;
    const bool strict_overlap_;
    const bool qualified_field_;
    const bool concise_;
    bool strictModeOk()const{return qualified_field_?pinnacle_field_mode_ok():overlap_mode_ok();}
    bool acquired_=false;
    unsigned started_=0,last_log_=0,last_feedback_=0;
    int stage_=-1;
    unsigned warnings_=0;
    static constexpr bool combined=true;
    bool p14_baseline_driver_fault=false;
    unsigned last_bits[22]{},high_since[22]{};
    bool high_current[22]{};
    bool healthy_lift(bool capture=false){
        if(!mechanism_hw.healthy()){
            telemetry::printf("LIFT HEALTH: device/config mismatch\n");return false;
        }
        for(int port:{13,14,15}){
            errno=0;const auto raw_bits=pros::c::motor_get_faults(port);
            const bool fault_valid=!errno&&raw_bits!=unsigned(PROS_ERR);
            const auto bits=fault_valid?raw_bits:last_bits[port];
            // The shared mechanism health guard above owns fault policy.
            // This second read is for the experiment log only.
            errno=0;const auto t=pros::c::motor_get_temperature(port);
            if(errno||!std::isfinite(t)||t<0){
                telemetry::printf("LIFT OPTIONAL TEMPERATURE READ INVALID port=%d\n",port);
            }else if(t>=50){
                telemetry::printf("LIFT HEALTH: temperature port=%d value=%.2f\n",port,t);return false;
            }
            errno=0;const auto ma=pros::c::motor_get_current_draw(port);
            if(errno||ma<0){high_current[port]=false;continue;}
            if(capture||last_bits[port]!=bits){
                telemetry::printf("LIFT MOTOR port=%d faults=%lu current_ma=%ld temp_c=%.1f\n",port,(unsigned long)bits,(long)ma,t);
                last_bits[port]=bits;
            }
            const unsigned now=pros::millis();
            if(ma>2000){
                if(!high_current[port]){high_current[port]=true;high_since[port]=now;}
                if(now-high_since[port]>=200u){
                    telemetry::printf("LIFT %s: sustained current port=%d value=%ld\n",combined?"WARNING":"HEALTH",port,(long)ma);
                    if(!combined)return false;
                    high_since[port]=now;
                }
            }else high_current[port]=false;
        }
        return true;
    };
public:
    // Enabled only by the reviewed simple-route practice entry. Legacy routes unchanged.
    bool automatic_toggle_enabled_=false,automatic_toggle_ready_=false;
    int automatic_toggle_last_=0,automatic_toggle_state_=-1;
    bool enableAutomaticToggle(){
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
        Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        if(!autonomous_allowed()||!pinnacle_active||!emergency_clear())return false;
        robot::toggle_auto::autoToggleReset(now());
        automatic_toggle_enabled_=true;automatic_toggle_ready_=false;automatic_toggle_last_=0;automatic_toggle_state_=-1;
        return true;
    }
    bool automaticToggleReady()const{return automatic_toggle_ready_;}
    explicit NativePort(unsigned deadline=pinnacle_deadline_ms,bool strict_overlap=false,bool field=false,bool concise=false,bool practice_recovery=false,bool fast_lift_trial=false)
      :lift_(autons::pinnacle_optimization_mode(),practice_recovery&&!field&&strict_overlap,practice_recovery&&!field&&strict_overlap,fast_lift_trial&&practice_recovery&&!field&&strict_overlap),deadline_(deadline),strict_overlap_(strict_overlap),qualified_field_(field),concise_(concise){}
    bool begin() override {
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
        if(pinnacle::config::calibration_only||!ready||!mechanisms_ready.load()||!odom_ready.load()||faulted||!auton_mode()||!emergency_clear())return false;
        revoke("command transition",false);drain_native();
        {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}if(faulted||!raw_zero())return false;}
        Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        const bool lz=mechanism_hw.write_lift({});const bool tz=mechanism_hw.write_toggle(0);
        if(!lz||!tz)return false;
        started_=robot::competition::active()?robot::competition::started():pros::millis();
        last_log_=started_-50;last_feedback_=started_-200;
        const double p=mechanism_hw.lift_position();
        if(strict_overlap_){
            if(!strictModeOk())return false;
            // Preserve measured stationarity; shared native_health below owns motor policy.
            for(int port:{6,4,3,2}){
                errno=0;const double rpm=pros::c::motor_get_actual_velocity(port);
                if(errno||!std::isfinite(rpm)||std::abs(rpm)>5)return false;
            }
            low_power=false;
        }
        if(!healthy_lift(true)||!sensors_healthy()||!native_health(true,!strict_overlap_)||!lift_.begin(p,started_))return false;
        lift_test_started=started_;lift_test_beat=started_;
        {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}
         if(!auton_mode()||(strict_overlap_&&!strictModeOk())||!emergency_clear()||faulted||stop_pending.load())return false;
         low_power=false;active_pinnacle_deadline_ms=deadline_;overlap_diagnostic=strict_overlap_;pinnacle_field_session=qualified_field_;pinnacle_active=true;owner=Owner::autonomous;reason="pinnacle commands running";}
        acquired_=true;
        telemetry::printf("PINNACLE COMMANDS: UNLOADED OPEN FIELD ONLY; no goal/preload; final heading warning only; A/disable stops\n");
        telemetry::printf("LIFT TEST START clearance=authored score=0.00 raise_cap_mv=%d lower_cap_mv=%d high_raise_cap_mv=%d kp=80.00 ki=500.00 tolerance=4.00 home_tolerance=%.2f settle_ms=200 home_feedback_floor=%.2f\n",lift_.raiseCap(),lift_.lowerCap(),lift_.highRaiseCap(),lift_.settleTolerance(0),lift_.lowerFeedbackFloor());
        return true;
    }
    // New Pinnacle path only. Existing home-release and V8 paths are unchanged.
    bool pinnacleStationary(){
        NativeStationarity s;
        s.authorized=acquired_&&strict_overlap_&&owner==Owner::autonomous&&ready&&!faulted&&
            strictModeOk()&&emergency_clear()&&now()-started_<deadline_;
        s.feedback_valid=true;s.motion_active=chassis.isInMotion();
        s.left_command=left_command.load();s.right_command=right_command.load();
        const auto q=chassis.getPose();s.pose={q.x,q.y,q.theta};unsigned i=0;
        for(int port:{6,4,3,2}){errno=0;s.rpm[i++]=pros::c::motor_get_actual_velocity(port);s.feedback_valid&=!errno;}
        return stationaryFeedback(s)&&owner==Owner::autonomous&&!faulted&&strictModeOk()&&emergency_clear();
    }
    bool pinnacleOpen(Pose release,double target,double xy,double heading,double lift_tolerance){
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        if(!strict_overlap_||!(pinnacle::config::select_preload_fallback?pinnacle::config::preload_review_approved:pinnacle::config::native_review_approved)||!pinnacleStationary())return false;
        const double lift=mechanism_hw.lift_position();const auto q=chassis.getPose();
        if(!healthy_lift()||!std::isfinite(lift)||!std::isfinite(target)||!lift_.status().settled||
            std::abs(lift-target)>lift_tolerance||std::hypot(q.x-release.x,q.y-release.y)>xy||
            std::abs(pinnacle::headingError(q.theta,release.heading))>heading)return false;
        return mechanism_controller.pinnacle_claw(true);
    }
    bool pinnacleClose(Pose target,double lift_target,double xy,double heading,double lift_tolerance){
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        if(!strict_overlap_||!(pinnacle::config::select_preload_fallback?pinnacle::config::preload_review_approved:pinnacle::config::native_review_approved)||!pinnacleStationary()||!healthy_lift())return false;
        const auto q=chassis.getPose();const double z=mechanism_hw.lift_position();
        if(!std::isfinite(z)||!std::isfinite(lift_target)||!lift_.status().settled||std::abs(z-lift_target)>lift_tolerance||
           std::hypot(q.x-target.x,q.y-target.y)>xy||std::abs(pinnacle::headingError(q.theta,target.heading))>heading)return false;
        return mechanism_controller.pinnacle_claw(false);
    }
    void pinnacleStopMotion(){
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return;}
        {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return;}owner=Owner::none;if(!raw_zero())faulted=true;}
        drain_native(); // revoked outputs until the canceled native writer has drained
        {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return;}
         if(acquired_&&!faulted&&strict_overlap_&&strictModeOk()&&emergency_clear()&&now()-started_<deadline_)
            owner=Owner::autonomous;
        }
    }
    void enableSecondScoreHomeHold(){
        second_score_home_hold_=true;
        home_hold_={};
        telemetry::printf("SECOND SCORE HOME HOLD enabled: target=0, engage<=1.25, release>=2.5, support=1000..1800 mV; lower guard unchanged\n");
    }
    unsigned now() override {return pros::millis();}
    void delay10() override {pros::delay(10);}
    bool service(Sample& sample) override {
        int mv=0;const unsigned t=now();
        {
            Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
            const auto reject=[&](const char* cause){
                telemetry::printf("CALIBRATION SERVICE FAIL stage=%d cause=%s runtime=%s elapsed=%u heartbeat_age=%u\n",stage_,cause,reason.load(),t-started_,now()-lift_test_beat.load());return false;
            };
            if(!acquired_)return reject("not acquired");
            if(owner!=Owner::autonomous)return reject("ownership lost");
            if(faulted)return reject("fault latched");
            if(!auton_mode()||(strict_overlap_&&!strictModeOk()))return reject("mode/field/disabled");
            if(!emergency_clear())return reject("A/controller");
            if(t-started_>=deadline_)return reject("deadline");
            Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
            sample.lift=mechanism_hw.lift_position();
            if(!healthy_lift()){
                mechanism_hw.write_lift({});return reject("lift hardware health");
            }
            const bool was_recovering=lift_.recovering();
            if(!lift_.update(sample.lift,t,mv)){
                telemetry::printf("CALIBRATION LIFT DETAIL position=%.3f target=%.3f result=%d home_feedback_floor=%.3f\n",sample.lift,lift_.status().target,(int)lift_.status().result,lift_.lowerFeedbackFloor());
                mechanism_hw.write_lift({});return reject("lift PI update/envelope");
            }
            if(was_recovering!=lift_.recovering())telemetry::printf("SIMPLE LIFT HOME RECOVERY active=%d p=%.3f mv=%d\n",(int)lift_.recovering(),sample.lift,mv);
            // The existing sample, watchdog, health and envelope checks above
            // have all passed. Never issue support on a rejected sample.
            mv=home_hold_.apply(second_score_home_hold_,lift_.status().target,sample.lift,mv);
            if(!auton_mode()||(strict_overlap_&&!strictModeOk()))return reject("mode changed before lift write");
            if(!emergency_clear())return reject("A/controller before lift write");
            if(!mechanism_hw.write_lift({false,mv}))return reject("lift write");
            const auto st=lift_.status();
            sample.settled=st.settled&&st.result==mechanisms::LiftResult::reached;
            sample.lift_ok=true;lift_test_beat=now();
            if(automatic_toggle_enabled_){
                const auto a=robot::toggle_auto::autoToggleCommand(now());
                if(!auton_mode()||!strictModeOk()||!emergency_clear()||now()-started_>=deadline_)return reject("mode/deadline before Toggle write");
                if(a.command!=automatic_toggle_last_){
                    if(!mechanism_hw.write_toggle(a.command)){
                        const bool zero=mechanism_hw.write_toggle(0);record_toggle_command(zero?0:999);
                        if(!zero)return reject("automatic Toggle zero unconfirmed");
                        automatic_toggle_enabled_=false;automatic_toggle_ready_=true;automatic_toggle_last_=0;
                        telemetry::printf("AUTO TOGGLE DISABLED: write failed; zero acknowledged\n");
                    }else{automatic_toggle_last_=a.command;record_toggle_command(a.command);}
                }
                if(automatic_toggle_enabled_){
                    automatic_toggle_ready_=a.departure_ready;
                    if(automatic_toggle_state_!=int(a.state)){
                        automatic_toggle_state_=int(a.state);
                        telemetry::printf("AUTO TOGGLE ms=%u state=%d cmd=%d ready=%d\n",now()-started_,automatic_toggle_state_,a.command,(int)a.departure_ready);
                    }
                }
                lift_test_beat=now();
            }
        }
        const auto q=chassis.getPose();sample.pose={q.x,q.y,q.theta};sample.moving=chassis.isInMotion();
        if(t-last_log_>=(concise_?250u:50u)){
            last_log_=t;
            telemetry::printf("PINNACLE POSE ms=%u stage=%d x=%.3f y=%.3f h=%.2f lift=%.2f target=%.2f settled=%d mv=%d drive_l=%d drive_r=%d\n",t-started_,stage_,q.x,q.y,q.theta,sample.lift,lift_.status().target,(int)sample.settled,mv,left_command.load(),right_command.load());
        }
        if(!concise_&&sample.moving&&t-last_feedback_>=200u){
            last_feedback_=t;
            telemetry::printf("PINNACLE FEEDBACK ms=%u stage=%d p7_cdeg=%ld p5_cdeg=%ld rpm6=%.1f rpm4=%.1f rpm3=%.1f rpm2=%.1f\n",t-started_,stage_,(long)hw::vertical.get_position(),(long)hw::horizontal.get_position(),hw::left.get_actual_velocity(0),hw::left.get_actual_velocity(1),hw::right.get_actual_velocity(0),hw::right.get_actual_velocity(1));
        }
        return true;
    }
    bool setPose(Pose p) override {
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
        if(!autonomous_allowed()||!emergency_clear())return false;
        chassis.setPose(p.x,p.y,p.heading);return true;
    }
    bool claw(bool open,Pose release={}) override {
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        if(!autonomous_allowed()||!pinnacle_active||!emergency_clear()||now()-started_>=deadline_)return false;
        // The executor rechecks pose and lift immediately before open. Re-read P16
        // under the output lock as the original V8 release path does.
        if(open){
            const auto p=mechanism_hw.lift_position();const auto q=chassis.getPose();
            if(!std::isfinite(p)||std::abs(p)>4||!lift_.status().settled||chassis.isInMotion()||
               !std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.theta)||std::hypot(q.x-release.x,q.y-release.y)>1)return false;
        }
        if(!mechanism_controller.pinnacle_claw(open))return false;
        if(open)telemetry::printf("PINNACLE CLAW OPEN ms=%u lift=%.2f\n",now()-started_,mechanism_hw.lift_position());
        return true;
    }
    // Dedicated recorded route only: elevated release, using the same owner,
    // locks, settled lift and finite pose; strict 1-inch envelope by default.
    // Only the explicitly unloaded skills diagnostic opts out of XY gating.
    bool recordedOpen(Pose release,double target,bool strict_position=true){
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        if(!autonomous_allowed()||!pinnacle_active||!emergency_clear()||now()-started_>=deadline_)return false;
        const double p=mechanism_hw.lift_position();const auto q=chassis.getPose();
        if(!healthy_lift()||!std::isfinite(p)||!lift_.settleAccepted(target,p)||!lift_.status().settled||
           chassis.isInMotion()||!std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.theta)||
           (strict_position&&std::hypot(q.x-release.x,q.y-release.y)>1))return false;
        if(!mechanism_controller.pinnacle_claw(true))return false;
        telemetry::printf(stage_>=40?"SECOND SCORE CLAW OPEN ms=%u lift=%.2f\n":stage_>=20?"RECORDED STACK CLAW OPEN ms=%u lift=%.2f\n":"RECORDED PRELOAD CLAW OPEN ms=%u lift=%.2f\n",now()-started_,p);return true;
    }
    bool recordedToggle(int cmd){
        if(automatic_toggle_enabled_&&cmd!=0)return false; // no second Toggle writer in simple route
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        if(cmd!=0){
            if(!autonomous_allowed()||!pinnacle_active||!emergency_clear()||now()-started_>=deadline_)return false;
            // write_toggle performs the shared motor-health checks.
        }
        const bool ok=mechanism_hw.write_toggle(cmd);
        return ok;
    }
    // Only the simple, non-field practice route may use this final-line writer.
    // No second native motion writer; existing DriveMotors guards remain in force.
    bool practiceLineOutput(int l,int r){
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
        if(!acquired_||!strict_overlap_||qualified_field_||pros::competition::is_field_control()||!strictModeOk()||
           !autonomous_allowed()||!pinnacle_active||!emergency_clear()||
           now()-started_>=deadline_||chassis.isInMotion()||std::abs(l)>45||std::abs(r)>45)return false;
        if(hw::left.move(l)!=1)return false;
        return hw::right.move(r)==1;
    }
    bool motion(const Command& c) override {
        {
            Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
            if(!autonomous_allowed()||!pinnacle_active||!emergency_clear())return false;
        }
        // Match V8 dispatch: never hold the transition lock while LemLib may
        // acquire its motion mutex. Every native output still checks ownership;
        // cancellation racing this call cannot regain motor permission.
        if(c.kind==Kind::point)chassis.moveToPoint(c.target.x,c.target.y,c.timeout,
            {.forwards=c.point.forwards,.maxSpeed=c.point.maxSpeed,.minSpeed=c.point.minSpeed,.earlyExitRange=c.point.earlyExitRange});
        else if(c.kind==Kind::pose)chassis.moveToPose(c.target.x,c.target.y,c.target.heading,c.timeout,
            {.forwards=c.pose.forwards,.horizontalDrift=c.pose.horizontalDrift,.lead=c.pose.lead,
             .maxSpeed=c.pose.maxSpeed,.minSpeed=c.pose.minSpeed,.earlyExitRange=c.pose.earlyExitRange});
        else if(c.kind==Kind::heading)chassis.turnToHeading(c.target.heading,c.timeout,
            {.maxSpeed=c.turn.maxSpeed,.minSpeed=c.turn.minSpeed,.earlyExitRange=c.turn.earlyExitRange});
        else return false;
        return true;
    }
    bool lift(double target,unsigned timeout) override {
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        if(!autonomous_allowed()||!pinnacle_active||!emergency_clear())return false;
        if(!lift_.target(target,timeout,mechanism_hw.lift_position(),now()))return false;
        home_hold_={};
        telemetry::printf(target>0?"PINNACLE RAISE\n":"PINNACLE LOWER to 0.00; open claw after settle\n");return true;
    }
    void stage(int id) override {stage_=id;telemetry::printf("PINNACLE STAGE %d ms=%u\n",id,now()-started_);}
    void driveExit(int id,unsigned elapsed) override {
        const auto q=chassis.getPose();telemetry::printf("PINNACLE DRIVE EXIT stage=%d elapsed_ms=%u x=%.3f y=%.3f h=%.2f\n",id,elapsed,q.x,q.y,q.theta);
    }
    void headingWarning(float error) override {++warnings_;telemetry::printf("PINNACLE WARNING final heading error=%.2f; continuing unloaded lift test\n",error);}
    void finish(const char* failure) override {
        if(!acquired_)return;
        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return;}
        {Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return;}if(!mechanism_hw.write_lift({}))failure="lift stop write";}
        if(failure)telemetry::printf("PINNACLE STOP DETAIL stage=%d route_reason=%s runtime_reason=%s elapsed_ms=%u\n",stage_,failure,reason.load(),now()-started_);
        revoke(failure?failure:"pinnacle commands complete",failure!=nullptr);drain_native();acquired_=false;
        telemetry::printf("PINNACLE TRACE %s warnings=%u lift_available=1 reason=%s (not scoring qualification)\n",failure?"STOPPED":"COMPLETE",warnings_,failure?failure:"complete");
    }
};
}
// Composition keeps the new experimental contract out of the old executor.
class PinnacleNativeAdapter final : public pinnacle::Port {
    NativePort native_;
    bool loader_armed_=false,latest_lift_settled_=false,latest_sample_valid_=false;
    Sample latest_sample_{};
    unsigned stage_started_=0,previous_lift_at_=0;
    double previous_lift_=pinnacle::unknown,lift_velocity_=pinnacle::unknown;
    pinnacle::FrontProfile front_profile_=pinnacle::FrontProfile::none;
    const pinnacle::SensorGeometry* selectedGeometry(int index,double lift){
        if(index<0||index>=3)return nullptr;
        if(index==1)return pinnacle::frontGeometry(pinnacle::config::front_geometry,front_profile_,lift,lift_velocity_,latest_lift_settled_);
        return &pinnacle::config::geometry[index];
    }
public:
    explicit PinnacleNativeAdapter(unsigned deadline):native_(deadline,true,pinnacle::config::authorization==pinnacle::NativeAuthorization::field){}
    bool begin() override {return (pinnacle::config::select_preload_fallback?pinnacle::config::preload_review_approved:pinnacle::config::native_review_approved)&&native_.begin();}
    unsigned now() override{return native_.now();}
    void delay10() override{native_.delay10();}
    bool service(Sample& s) override{
        // Retain native service qualification/health checks; no extra raw fault-report veto.
        const bool ok=native_.service(s);latest_lift_settled_=ok&&s.settled;
        latest_sample_valid_=ok&&pinnacle::finite(s.pose)&&std::isfinite(s.lift)&&s.lift_ok;
        if(latest_sample_valid_)latest_sample_=s;
        const unsigned t=now();
        if(t!=previous_lift_at_){lift_velocity_=std::isfinite(previous_lift_)?(s.lift-previous_lift_)*1000./(t-previous_lift_at_):pinnacle::unknown;previous_lift_=s.lift;previous_lift_at_=t;}
        return ok;
    }
    bool setPose(Pose p) override{return native_.setPose(p);}
    bool claw(bool open,Pose p={}) override{return !open&&native_.claw(false,p);}
    bool motion(const Command& c) override{return native_.motion(c);}
    bool lift(double d,unsigned ms) override{return native_.lift(d,ms);}
    void stage(int n) override{loader_armed_=false;stage_started_=now();native_.stage(n);}
    void configureStage(const pinnacle::Stage& s) override{front_profile_=s.front_profile;}
    void stageResult(unsigned i,const pinnacle::Stage& s,unsigned ms,const char* error) override{
        telemetry::printf("PINNACLE STAGE index=%u action=%u ms=%u result=%s\n",i,static_cast<unsigned>(s.action),ms,error?error:"complete");
        const auto& q=latest_sample_;
        telemetry::printf("PINNACLE ENDPOINT index=%u valid=%d target=(%.3f,%.3f,%.2f) actual=(%.3f,%.3f,%.2f) lift_target=%.2f lift_actual=%.2f moving=%d\n",
            i,int(latest_sample_valid_),s.target.x,s.target.y,s.target.heading,q.pose.x,q.pose.y,q.pose.heading,
            s.action==pinnacle::Action::navigate?s.navigation.lift_target:s.lift,q.lift,int(q.moving));
    }
    void finish(const char* e) override{native_.finish(e);}
    bool stationary() override{return native_.pinnacleStationary();}
    bool openAt(Pose p,double z,double xy,double h,double lt) override{return native_.pinnacleOpen(p,z,xy,h,lt);}
    bool closeAt(Pose p,double z,double xy,double h,double lt) override{return native_.pinnacleClose(p,z,xy,h,lt);}
    bool loaderClear() override{
        if(pinnacle::config::authorization==pinnacle::NativeAuthorization::field){
            return stationary()&&pinnacle::config::field_clearance_qualified&&pinnacle::config::field_clearance_signal&&
                pinnacle::config::field_clearance_signal(stage_started_,now());
        }
        if(!pinnacle::config::loader_confirmation_enabled||!stationary())return false;
        errno=0;const int r2=hw::controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
        if(errno||(r2!=0&&r2!=1)){loader_armed_=false;return false;}
        if(r2==0){loader_armed_=true;return false;}
        if(!loader_armed_)return false;
        loader_armed_=false;
        telemetry::printf("PINNACLE LOADER CLEAR: fresh operator R2 confirmation; human observed, not sensor inferred\n");
        return true;
    }
    pinnacle::Range range(int index) override{return pinnacle::readRange(index);}
    bool geometryValid(int index,double lift) override{
        if(index<0||index>=3)return false;
        const auto* profile=selectedGeometry(index,lift);if(!profile)return false;
        const auto& g=*profile;
        if(g.lift_mounted&&!g.stack_visibility_qualified){
            Lock mechanism(mechanism_mutex,0);if(!mechanism)return false; // unavailable observation, not an actuator fault
            const auto st=mechanism_controller.status();
            if(!st.claw_known||!st.claw_open)return false;
        }
        return g.calibrated&&std::isfinite(g.x)&&std::isfinite(g.y)&&std::isfinite(g.yaw)&&
            (!g.lift_mounted||(latest_lift_settled_&&std::isfinite(g.lift)&&std::isfinite(g.lift_tolerance)&&g.lift_tolerance>=0&&std::abs(lift-g.lift)<=g.lift_tolerance));
    }
    void stopMotion() override{native_.pinnacleStopMotion();}
    bool checkpoint(const pinnacle::Stage& stage,const Sample&) override{
        if(stage.sensor<0||stage.sensor>=3)return false;
        std::array<pinnacle::Range,3> readings;Sample current{};
        for(auto& r:readings){
            if(!service(current)||!stationary())return false;
            r=range(stage.sensor);delay10();
        }
        if(!service(current)||!stationary())return false;
        const auto* geometry=selectedGeometry(stage.sensor,current.lift);
        if(!geometry){telemetry::printf("PINNACLE WALL SKIP: unqualified front profile/lift motion\n");return true;}
        if(!pinnacle::config::apply_distance_corrections){
            const auto shadow=pinnacle::shadowCorrection(current.pose,*geometry,stage.wall,readings,now(),0,current.lift,current.settled,false);
            telemetry::printf("DISTANCE SHADOW accepted=%d reason=%s original=%.3f,%.3f,%.2f proposed=%.3f,%.3f,%.2f applied=0\n",bool(shadow),shadow?"proposal_only":shadow.reason,current.pose.x,current.pose.y,current.pose.heading,shadow.pose.x,shadow.pose.y,shadow.pose.heading);
            return true;
        }
        const auto correction=pinnacle::wallCorrection(current.pose,*geometry,stage.wall,
            readings,now(),0,current.lift,current.settled,!geometryValid(stage.sensor,current.lift));
        if(!correction){telemetry::printf("PINNACLE WALL SKIP reason=%s\n",correction.reason);return true;}
        // Explicit stationary checkpoint only; never a boot or arbitrary sensor reset.
        if(!pinnacle::config::apply_distance_corrections){telemetry::printf("DISTANCE PROPOSAL applied=0 original=%.3f,%.3f,%.2f proposed=%.3f,%.3f,%.2f\n",current.pose.x,current.pose.y,current.pose.heading,correction.pose.x,correction.pose.y,correction.pose.heading);return true;}
        return setPose(correction.pose);
    }
};
void runConfiguredPinnacle(){
    if(!(pinnacle::config::select_preload_fallback?pinnacle::config::preload_review_approved:pinnacle::config::native_review_approved)){telemetry::printf("PINNACLE LOCKED: native review, calibration and loader-clear input pending\n");return;}
    const auto plan=pinnacle::config::select_preload_fallback?pinnacle::config::preload_plan:pinnacle::authoredPlan();
    const bool selected_skills=pinnacle::config::override_route==pinnacle::config::OverrideRoute::skills;
    if(plan.skills!=selected_skills||(plan.skills&&(!pinnacle::config::skills_native_review_approved||
       (pinnacle::config::authorization==pinnacle::NativeAuthorization::field&&!pinnacle::config::skills_field_qualified)))){
        telemetry::printf("PINNACLE LOCKED: explicit Skills selection and independent review required\n");return;
    }
    if(pinnacle::config::select_preload_fallback&&!plan.preload_only){telemetry::printf("PINNACLE LOCKED: preload-only plan is diagnostic only\n");return;}
    if(pinnacle::config::authorization==pinnacle::NativeAuthorization::field&&!(pinnacle::config::select_preload_fallback?pinnacle::config::preload_competition_qualified:pinnacle::config::field_autonomous_qualified))return;
    PinnacleNativeAdapter port(plan.deadline);
    const auto r=pinnacle::execute(plan,port);
    telemetry::printf("PINNACLE OFFLINE ROUTE result=%s stage=%u\n",r?"complete":r.error,(unsigned)r.command);
}
// Minimal imperative route authoring on the same serialized native lift/drive
// service. This does not activate the legacy single-preload validator or a new
// task. Practice uses the physical switch and normal current guards.
struct Routine::State {
    NativePort& port;
    const unsigned start, deadline;
    Sample sample{};
    const char* failure=nullptr;
    double lift_target=0;
    // T62 HOME RECOVERY: opt-in supervised home route.
    bool home_recovery=false;
    unsigned operation_sequence=0, active_operation=0;
    const char* active_operation_name="startup";
    struct Operation {
        State& state;
        const char* name;
        const unsigned id, parent, began;
        const char* parent_name;
        Operation(State& s,const char* n):state(s),name(n),id(++s.operation_sequence),
            parent(s.active_operation),began(s.port.now()),parent_name(s.active_operation_name){
            s.active_operation=id;s.active_operation_name=name;
            telemetry::printf("SIMPLE OP BEGIN id=%u parent=%u op=%s at=%u left=%u\n",id,parent,name,
                began-s.start,remaining());
        }
        unsigned remaining()const{const unsigned e=state.port.now()-state.start;return e<state.deadline?state.deadline-e:0u;}
        ~Operation(){
            telemetry::printf("SIMPLE OP END id=%u op=%s dt=%u at=%u left=%u result=%s\n",
                id,name,state.port.now()-began,state.port.now()-state.start,remaining(),state.failure?"FAIL":"OK");
            state.active_operation=parent;state.active_operation_name=parent_name;
        }
    };
    bool fail(const char* why){
        if(!failure){failure=why;
            telemetry::printf("SIMPLE OP FAIL id=%u op=%s at=%u reason=%s x=%.3f y=%.3f h=%.2f lift=%.2f target=%.2f\n",
                active_operation,active_operation_name,port.now()-start,why,sample.pose.x,sample.pose.y,
                sample.pose.heading,sample.lift,lift_target);
        }
        return false;
    }
    bool tick(){
        if(failure)return false;
        if(port.now()-start>=deadline)return fail("route deadline");
        if(!port.service(sample)||!sample.lift_ok||!std::isfinite(sample.lift)||
           !std::isfinite(sample.pose.x)||!std::isfinite(sample.pose.y)||!std::isfinite(sample.pose.heading))return fail("native service/feedback");
        return true;
    }
    bool waitStationary(unsigned ms){
        const unsigned t=port.now();
        do {if(!tick())return false;if(port.pinnacleStationary())return true;
            if(port.now()-t>=ms)return fail("stationarity wait expired");port.delay10();
        }while(true);
    }
    bool approachTimeout(Pose target,bool finalLine,const char* why){
        if(!port.practiceLineOutput(0,0))return fail("approach timeout stop rejected");
        // A timing boundary is not a navigation failure if the measured pose
        // is already in the existing scoring envelope. Never resume movement.
        const auto accepted=[&](){
            if(finalApproachAccepted(sample.pose,target))return true;

            // Home practice only: existing ordinary release envelope.
            return home_recovery&&
                std::isfinite(target.x)&&std::isfinite(target.y)&&
                std::isfinite(target.heading)&&
                std::hypot(sample.pose.x-target.x,
                           sample.pose.y-target.y)<=1.0&&
                std::abs(std::remainder(
                    double(sample.pose.heading-target.heading),
                    360.0))<=4.0;
        };

        if(!finalLine||!sample.settled||
           std::abs(sample.lift-lift_target)>4.||
           !accepted())return fail(why);

        if(!waitStationary(300u)||!tick())return false;

        if(!port.pinnacleStationary()||!sample.settled||
           std::abs(sample.lift-lift_target)>4.||
           !accepted())return fail(why);

        telemetry::printf(
            "APPROACH TIMEOUT CAPTURE VERIFIED; strict=%d home_recovery=%d\n",
            int(finalApproachAccepted(sample.pose,target)),
            int(home_recovery));

        return true;
    }
    bool wait(unsigned ms){
        if(failure)return false;
        const unsigned t=port.now();
        do {if(!tick())return false;if(port.now()-t>=ms)return true;port.delay10();}while(true);
    }
};
bool Routine::ok()const{return !s_.failure;}
bool Routine::delay(unsigned ms){
    State::Operation operation{s_,"delay"};return s_.wait(ms);}
bool Routine::move(Command c){
    State::Operation operation{s_,"motion"};
    if(!ok())return false;
    const auto finite=[](double v){return std::isfinite(v);};
    const auto params=[&](float max,float min,float early){return finite(max)&&finite(min)&&finite(early)&&max>0&&max<=127&&min>=0&&min<=max&&early>=0&&(early==0||min>0);};
    if(!finite(c.target.x)||!finite(c.target.y)||!finite(c.target.heading)||!c.timeout||c.timeout>10000)return s_.fail("invalid movement arguments");
    if(c.kind==Kind::point&&!params(c.point.maxSpeed,c.point.minSpeed,c.point.earlyExitRange))return s_.fail("invalid point speeds");
    if(c.kind==Kind::heading&&!params(c.turn.maxSpeed,c.turn.minSpeed,c.turn.earlyExitRange))return s_.fail("invalid turn speeds");
    if(c.kind==Kind::pose&&(!params(c.pose.maxSpeed,c.pose.minSpeed,c.pose.earlyExitRange)||!finite(c.pose.lead)||c.pose.lead<0||c.pose.lead>1||!finite(c.pose.horizontalDrift)||c.pose.horizontalDrift<0||c.pose.horizontalDrift>15))return s_.fail("invalid pose parameters");
    if(!s_.tick())return false;
    // A requested timeout is a maximum, not a predicted duration. Keep the
    // hard deadline and reserve time for the existing controlled stop.
    const unsigned elapsed=s_.port.now()-s_.start;
    const unsigned remaining=elapsed<s_.deadline?s_.deadline-elapsed:0u;
    if(remaining<=450u)return s_.fail("insufficient motion/stop budget");
    if(c.timeout>remaining-350u){c.timeout=remaining-350u;telemetry::printf("SIMPLE MOTION BUDGET clipped_ms=%u\n",c.timeout);}
    telemetry::printf("SIMPLE OP TARGET id=%u kind=%u x=%.3f y=%.3f h=%.2f timeout=%u\n",
        s_.active_operation,unsigned(c.kind),c.target.x,c.target.y,c.target.heading,c.timeout);
    const unsigned t=s_.port.now();
    if(!s_.port.motion(c))return s_.fail("native motion rejected");
    // Continue the single existing lift service while LemLib executes motion.
    do {s_.port.delay10();if(!s_.tick())return false;
        if(s_.sample.moving&&s_.port.now()-t>c.timeout+150u)return s_.fail("motion watchdog");
    }while(s_.sample.moving||s_.port.now()-t<100u);
    // AUTO1 verified movement handoff.
    if(!s_.port.pinnacleStationary())
        s_.port.pinnacleStopMotion();

    const unsigned settle_started=s_.port.now();
    do {
        if(!s_.tick())return false;
        if(s_.port.pinnacleStationary())break;
        if(s_.port.now()-settle_started>=500u)
            return s_.fail("drive failed to settle after native motion");
        s_.port.delay10();
    }while(true);
    telemetry::printf("SIMPLE DRIVE STOP VERIFIED\n");
    telemetry::printf("SIMPLE DRIVE END ms=%u x=%.3f y=%.3f h=%.2f; native return, verify endpoint\n",s_.port.now()-t,s_.sample.pose.x,s_.sample.pose.y,s_.sample.pose.heading);
    return true;
}
bool Routine::moveToPoint(float x,float y,unsigned ms,MoveToPointParams p){return move(robot::auton::moveToPoint(x,y,ms,p));}
bool Routine::turnToHeading(float h,unsigned ms,TurnToHeadingParams p){return move(robot::auton::turnToHeading(h,ms,p));}
bool Routine::moveToPose(float x,float y,float h,unsigned ms,MoveToPoseParams p){return move(robot::auton::moveToPose({x,y,h},ms,p));}
bool Routine::liftTo(double target,unsigned timeout){
    State::Operation operation{s_,"lift_target"};
    if(!ok())return false;
    if(!std::isfinite(target)||target<0||target>V8LiftService::extended_target_ceiling||!timeout||timeout>4000)return s_.fail("invalid lift target/timeout");
    if(!s_.tick())return false;
    const unsigned elapsed=s_.port.now()-s_.start;
    const unsigned remaining=elapsed<s_.deadline?s_.deadline-elapsed:0u;
    if(remaining<=250u)return s_.fail("insufficient lift/settle budget");
    if(timeout>remaining-50u){timeout=remaining-50u;telemetry::printf("SIMPLE LIFT BUDGET clipped_ms=%u\n",timeout);}
    telemetry::printf("SIMPLE OP LIFT id=%u target=%.2f timeout=%u\n",s_.active_operation,target,timeout);
    if(!s_.port.lift(target,timeout))return s_.fail("lift target rejected");
    s_.lift_target=target;return true;
}
bool Routine::waitForLift(){
    State::Operation operation{s_,"lift_wait"};
    if(!ok())return false;
    do {if(!s_.tick())return false;
        const auto envelope=mechanisms::lift_tolerances::settling(s_.lift_target,true);
        if(s_.sample.settled&&envelope.accepts(s_.lift_target,s_.sample.lift))
            return true;
        s_.port.delay10();
    }while(true);
}
bool Routine::prepareStackPickup(Pose staging,Pose pickup){
    State::Operation operation{s_,"pickup"};
    if(!ok()||!s_.tick())return false;
    if(!std::isfinite(staging.x)||!std::isfinite(staging.y)||!std::isfinite(staging.heading)||
       !std::isfinite(pickup.x)||!std::isfinite(pickup.y)||!std::isfinite(pickup.heading))
        return s_.fail("invalid pickup geometry");
    constexpr double rad=0.017453292519943295;
    const double sn=std::sin(pickup.heading*rad),cs=std::cos(pickup.heading*rad);
    const auto angleError=[](double a,double b){return std::abs(std::remainder(a-b,360.0));};
    const auto range=[&](){return std::hypot(pickup.x-s_.sample.pose.x,pickup.y-s_.sample.pose.y);};
    const auto forward=[&](){return (pickup.x-s_.sample.pose.x)*sn+(pickup.y-s_.sample.pose.y)*cs;};
    const auto lateral=[&](){return (pickup.x-s_.sample.pose.x)*cs-(pickup.y-s_.sample.pose.y)*sn;};
    const auto stageError=[&](){return std::hypot(staging.x-s_.sample.pose.x,staging.y-s_.sample.pose.y);};
    const auto bearing=[&](Pose p){return std::atan2(p.x-s_.sample.pose.x,p.y-s_.sample.pose.y)/rad;};
    const auto corridor=[&](){return stageError()<=5.0&&forward()>=2.0&&forward()<=11.0&&
        std::abs(lateral())<=1.0&&angleError(bearing(pickup),pickup.heading)<=3.5;};
    if(!s_.waitStationary(250u)||!waitForLift())return false;
    telemetry::printf("T79 STAGING xy=%.3f limit=5.0 forward=%.3f lateral=%.3f\n",stageError(),forward(),lateral());
    if(!corridor()){
        // A single bounded forward correction, only with room and a near-straight route.
        const double stage_forward=(staging.x-s_.sample.pose.x)*sn+(staging.y-s_.sample.pose.y)*cs;
        if(stageError()>5.0||stageError()<0.5||forward()<6.5||forward()>11.0||
           stage_forward<0.5||std::abs(lateral())>2.0||angleError(bearing(staging),pickup.heading)>25.0)
            return s_.fail("pickup staging outside recoverable corridor");
        telemetry::printf("T79 STAGING CORRECTION\n");
        if(!turnToHeading(static_cast<float>(bearing(staging)),900,{.maxSpeed=35}))return false;
        if(!moveToPoint(staging.x,staging.y,1100,{.forwards=true,.maxSpeed=25.f}))return false;
        if(!s_.waitStationary(250u)||!s_.tick())return false;
        if(!corridor())return s_.fail("pickup staging correction outside corridor");
    }
    // Aim from measured location, not the nominal staging coordinates.
    telemetry::printf("T79 STAGING ACCEPT xy=%.3f forward=%.3f lateral=%.3f\n",stageError(),forward(),lateral());
    if(angleError(s_.sample.pose.heading,bearing(pickup))>1.5){
        if(!turnToHeading(static_cast<float>(bearing(pickup)),1000,{.maxSpeed=40}))return false;
    }
    if(!s_.waitStationary(250u)||!s_.tick())return false;
    if(!corridor()||angleError(s_.sample.pose.heading,bearing(pickup))>3.0||
       angleError(s_.sample.pose.heading,pickup.heading)>4.0)
        return s_.fail("pickup approach heading/corridor");
    telemetry::printf("T79 STACK1 FINAL APPROACH speed=25\n");
    if(!moveToPoint(pickup.x,pickup.y,2200,{.forwards=true,.maxSpeed=25.f}))return false;
    if(!s_.waitStationary(250u)||!s_.tick())return false;
    // One forward-only retry for a small undershoot. No blind backing or turning inside a stack.
    if(range()>1.0&&range()<=2.5&&forward()>1.0&&std::abs(lateral())<=0.25&&
       angleError(s_.sample.pose.heading,pickup.heading)<=4.0&&
       angleError(s_.sample.pose.heading,bearing(pickup))<=4.0){
        telemetry::printf("T79 PICKUP FORWARD CORRECTION remaining=%.3f\n",range());
        if(!moveToPoint(pickup.x,pickup.y,1000,{.forwards=true,.maxSpeed=25.f}))return false;
    }
    // Final pose is checked by the original strict route checkpoint before the claw closes.
    return true;
}
bool Routine::verifyPose(Pose measured){
    State::Operation operation{s_,"precision_pose"};
    if(!ok()||!s_.tick())return false;
    if(!std::isfinite(measured.x)||!std::isfinite(measured.y)||!std::isfinite(measured.heading))return s_.fail("invalid waypoint");
    if(!s_.waitStationary(250u))return false;
    const double xy=std::hypot(s_.sample.pose.x-measured.x,s_.sample.pose.y-measured.y);
    const double h=std::abs(std::remainder(double(s_.sample.pose.heading-measured.heading),360.0));
    telemetry::printf("SIMPLE WAYPOINT target=%.3f,%.3f,%.2f actual=%.3f,%.3f,%.2f xy=%.3f heading=%.2f\n",measured.x,measured.y,measured.heading,s_.sample.pose.x,s_.sample.pose.y,s_.sample.pose.heading,xy,h);
    if(xy<=1.0&&h<=4.0)return true;

    // One small forward correction, never an unrestricted retry.
    const double angle=double(s_.sample.pose.heading)*
        3.14159265358979323846/180.0;
    const double dx=measured.x-s_.sample.pose.x;
    const double dy=measured.y-s_.sample.pose.y;
    const double forward=dx*std::sin(angle)+dy*std::cos(angle);
    const double lateral=dx*std::cos(angle)-dy*std::sin(angle);

    if(s_.home_recovery&&xy<=1.75&&h<=4.0&&
       forward>=0.20&&std::abs(lateral)<=0.65){

        telemetry::printf(
            "T62 WAYPOINT RECOVERY xy=%.3f heading=%.2f\n",xy,h);

        if(!moveToPose(
            measured.x,measured.y,measured.heading,900,
            {.forwards=true,.lead=.0f,.maxSpeed=35.f,
             .minSpeed=20.f,.earlyExitRange=.35f}
        ))return false;

        if(!s_.waitStationary(250u)||!s_.tick())return false;

        const double after=std::hypot(
            s_.sample.pose.x-measured.x,
            s_.sample.pose.y-measured.y);

        const double heading=std::abs(std::remainder(
            double(s_.sample.pose.heading-measured.heading),360.0));

        telemetry::printf(
            "T62 WAYPOINT RECOVERY RESULT xy=%.3f heading=%.2f\n",
            after,heading);

        if(after<=1.0&&heading<=4.0)return true;
    }

    return s_.fail("measured waypoint check");
}
bool Routine::verifyTransit(Pose measured,bool recover_curved){
    State::Operation operation{s_,"transit_pose"};
    if(!ok()||!s_.waitStationary(250u))return false;
    if(!std::isfinite(measured.x)||!std::isfinite(measured.y)||!std::isfinite(measured.heading))return s_.fail("invalid transit waypoint");
    const unsigned began=s_.port.now();
    // Zero-output re-observation only; no corrective turn, retry drive or odometry reset.
    do {
        if(!s_.tick())return false;
        if(!s_.port.pinnacleStationary())return s_.fail("transit stationarity lost");
        const double xy=std::hypot(s_.sample.pose.x-measured.x,s_.sample.pose.y-measured.y);
        const double heading=std::abs(std::remainder(double(s_.sample.pose.heading-measured.heading),360.));
        if(stagingTransitAccepted(s_.sample.pose,measured)){
            telemetry::printf("SIMPLE TRANSIT ACCEPT xy=%.3f h=%.2f observed_ms=%u\n",xy,heading,s_.port.now()-began);
            return true;
        }
        // Existing home-recovery outer bound, but never issue its corrective motion.
        if(xy>1.75||heading>8.0||s_.port.now()-began>=200u)break;
        s_.port.delay10();
    }while(true);
    if(recover_curved){
        const auto p=s_.sample.pose;

        const double dx=measured.x-p.x;
        const double dy=measured.y-p.y;
        const double xy=std::hypot(dx,dy);
        const double heading=std::abs(std::remainder(
            double(p.heading-measured.heading),360.0));

        if(xy<=5.0&&xy>1.5&&heading<=8.0){

            telemetry::printf(
                "B2B3 STAGING RECOVERY xy=%.3f limit=5.0\n",xy);

            if(!waitForLift())return false;

            float bearing=std::atan2(dx,dy)*57.29577951f;
            if(bearing<0.f)bearing+=360.f;

            if(!turnToHeading(
                bearing,1200,{.maxSpeed=40}
            ))return false;

            if(!moveToPoint(
                measured.x,measured.y,1500,
                {.forwards=true,.maxSpeed=35.f}
            ))return false;

            if(!turnToHeading(
                measured.heading,1200,{.maxSpeed=40}
            ))return false;

            return verifyTransit(measured,false);
        }
    }

    return s_.fail("transit outside bounded envelope");
}
bool Routine::verifyRetreatTransit(Pose measured){
    State::Operation operation{s_,"retreat"};
    if(!ok()||!s_.waitStationary(400u))return false;
    const auto p=s_.sample.pose;
    const bool pass=retreatTransitAccepted(p,measured);
    telemetry::printf("RETREAT TRANSIT %s xy=%.3f heading=%.2f\n",pass?"ACCEPT":"REJECT",std::hypot(p.x-measured.x,p.y-measured.y),std::abs(std::remainder(double(p.heading-measured.heading),360.)));
    if(pass)return true;

    const double angle=double(p.heading)*
        3.14159265358979323846/180.0;
    const double dx=measured.x-p.x;
    const double dy=measured.y-p.y;
    const double xy=std::hypot(dx,dy);
    const double heading=std::abs(std::remainder(
        double(p.heading-measured.heading),360.0));

    const double forward=dx*std::sin(angle)+dy*std::cos(angle);
    const double lateral=dx*std::cos(angle)-dy*std::sin(angle);

    if(s_.home_recovery&&xy<=1.75&&heading<=8.0&&
       forward<=-0.20&&std::abs(lateral)<=0.65){

        telemetry::printf("T62 RETREAT RECOVERY\n");

        if(!moveToPoint(
            measured.x,measured.y,900,
            {.forwards=false,.maxSpeed=35.f,
             .minSpeed=20.f,.earlyExitRange=.35f}
        ))return false;

        if(!s_.waitStationary(400u)||!s_.tick())return false;

        if(retreatTransitAccepted(s_.sample.pose,measured)){
            telemetry::printf("T62 RETREAT RECOVERY ACCEPT\n");
            return true;
        }
    }

    return s_.fail("retreat transit outside bounded tolerance");
}
bool Routine::finalApproach(Pose measured,unsigned timeout){return finalApproach(measured,timeout,8.f);}
bool Routine::finalApproach(Pose measured,unsigned timeout,float maxForward){
    State::Operation operation{s_,"final_approach"};
    if(!std::isfinite(maxForward)||maxForward<8.f||maxForward>10.5f)return s_.fail("invalid final approach range");
    if(!ok()||!s_.tick())return false;
    if(!timeout||timeout>(s_.deadline==60000u?3000u:1800u))return s_.fail("invalid final approach timeout");
    if(!s_.waitStationary(300u))return false;
    const unsigned start=s_.port.now();
    const unsigned elapsed=start-s_.start;
    const unsigned remaining=elapsed<s_.deadline?s_.deadline-elapsed:0u;
    if(remaining<=250u)return s_.fail("final approach deadline budget");
    timeout=std::min(timeout,remaining-150u);
    telemetry::printf("SIMPLE FINAL LINE target=%.3f,%.3f,%.2f budget=%u\n",measured.x,measured.y,measured.heading,timeout);
    int l=0,r=0;bool braking=false;
    for(;;){
        if(!s_.tick())return false; // route cleanup revokes and zeros outputs on failure
        // While decelerating, keep zero commanded; evaluate the capture
        // envelope only once actual wheel feedback confirms stationarity.
        const auto o=braking?FinalApproachOutput{true,true,0,0}:captureOrReject(rollingFinalOutput(s_.sample.pose,measured,maxForward),s_.sample.pose,measured,s_.sample.settled&&std::abs(s_.sample.lift-s_.lift_target)<=4.);
        if(!o.valid){
            s_.port.practiceLineOutput(0,0);
            telemetry::printf("FINAL LINE REJECT target=%.3f,%.3f,%.2f actual=%.3f,%.3f,%.2f xy=%.3f heading=%.2f lift=%.2f target_lift=%.2f settled=%d\n",
                measured.x,measured.y,measured.heading,s_.sample.pose.x,s_.sample.pose.y,s_.sample.pose.heading,
                std::hypot(s_.sample.pose.x-measured.x,s_.sample.pose.y-measured.y),std::remainder(double(measured.heading-s_.sample.pose.heading),360.),s_.sample.lift,s_.lift_target,int(s_.sample.settled));
            return s_.fail("final approach outside corridor");
        }
        if(o.arrived||braking){
            l=r=0;
            if(!s_.port.practiceLineOutput(0,0))return s_.fail("final approach stop rejected");
            braking=true;
            if(s_.port.pinnacleStationary()){
                if(finalApproachAccepted(s_.sample.pose,measured)){
                    telemetry::printf("SIMPLE FINAL LINE REACHED ms=%u x=%.3f y=%.3f h=%.2f\n",s_.port.now()-start,s_.sample.pose.x,s_.sample.pose.y,s_.sample.pose.heading);
                    return true;
                }
                braking=false; // same controller continues if coast moved outside tolerance
            }
        }else{
            l+=std::clamp(o.left-l,-3,3);r+=std::clamp(o.right-r,-3,3);
            if(!s_.port.practiceLineOutput(l,r))return s_.fail("final approach write rejected");
        }
        if(s_.port.now()-start>=timeout)return s_.approachTimeout(measured,true,"final approach timeout");
        s_.port.delay10();
    }
}
// Single existing guarded writer from curve entry to final scoring stop.
bool Routine::rollingApproach(Pose start,Pose stage,Pose measured,unsigned timeout){
    if(!ok()||!s_.tick())return false;
    if(!timeout||timeout>(s_.deadline==60000u?5000u:3500u)||!s_.waitStationary(300u))return s_.fail("rolling approach entry");
    RollingApproach path(start,stage,measured);
    if(!path.valid||RollingApproach::distance(s_.sample.pose,start)>1.0||
       std::abs(std::remainder(double(s_.sample.pose.heading-start.heading),360.))>4.)return s_.fail("rolling approach start geometry");
    const unsigned began=s_.port.now(), elapsed=began-s_.start;
    const unsigned remaining=elapsed<s_.deadline?s_.deadline-elapsed:0u;
    if(remaining<=350u)return s_.fail("rolling approach deadline budget");
    timeout=std::min(timeout,remaining-250u);
    telemetry::printf("AUTO1 V3.8 ROLLING START target=%.3f,%.3f,%.2f budget=%u\n",measured.x,measured.y,measured.heading,timeout);
    int l=0,r=0;bool braking=false,logged=false,holding=false,holdUsed=false;
    unsigned holdStarted=0;
    for(;;){
        if(!s_.tick())return false;
        const bool ready=s_.sample.settled&&std::abs(s_.sample.lift-s_.lift_target)<=4.;
        // Only one bounded stop-and-wait on missing lift clearance. Never move while waiting.
        if(holding){
            if(!s_.port.practiceLineOutput(0,0))return s_.fail("rolling clearance hold stop rejected");
            if(s_.port.now()-began>=timeout||s_.port.now()-holdStarted>=(s_.deadline==60000u?1000u:500u))return s_.fail("rolling clearance hold expired");
            if(!ready||!s_.port.pinnacleStationary()){s_.port.delay10();continue;}
            holding=false;
            telemetry::printf("ROLLING CLEARANCE HOLD READY; rechecking actual corridor\n");
        }
        auto o=braking?FinalApproachOutput{true,true,0,0}:path.output(s_.sample.pose,measured,ready);
        if(!o.valid&&!path.finalLine&&!holdUsed&&std::strcmp(path.failure,"lift not ready at rolling handoff")==0){
            if(!s_.port.practiceLineOutput(0,0))return s_.fail("rolling clearance hold stop rejected");
            l=r=0;holding=holdUsed=true;holdStarted=s_.port.now();
            telemetry::printf("ROLLING CLEARANCE HOLD; waiting at zero output\n");
            s_.port.delay10();continue;
        }
        if(path.finalLine)o=captureOrReject(o,s_.sample.pose,measured,ready);
        if(!o.valid){
            s_.port.practiceLineOutput(0,0);
            const double h=measured.heading*RollingApproach::rad;
            const double dx=measured.x-s_.sample.pose.x,dy=measured.y-s_.sample.pose.y;
            telemetry::printf("ROLLING REJECT reason=%s line=%d progress=%u forward=%.3f lateral=%.3f xy=%.3f heading=%.2f lift_ready=%d\n",path.failure,path.finalLine,path.progress,dx*std::sin(h)+dy*std::cos(h),dx*std::cos(h)-dy*std::sin(h),std::hypot(dx,dy),std::remainder(double(measured.heading-s_.sample.pose.heading),360.),ready);
            return s_.fail(path.failure);
        }
        if(path.finalLine&&!logged){logged=true;telemetry::printf("AUTO1 V3.8 ROLLING FINAL HANDOFF ms=%u x=%.3f y=%.3f h=%.2f prior=%d/%d\n",s_.port.now()-began,s_.sample.pose.x,s_.sample.pose.y,s_.sample.pose.heading,l,r);}
        if(o.arrived||braking){
            l=r=0;
            if(!s_.port.practiceLineOutput(0,0))return s_.fail("rolling stop rejected");
            braking=true;
            if(s_.port.pinnacleStationary()){
                if(finalApproachAccepted(s_.sample.pose,measured)){
                    telemetry::printf("AUTO1 V3.8 ROLLING REACHED ms=%u x=%.3f y=%.3f h=%.2f\n",s_.port.now()-began,s_.sample.pose.x,s_.sample.pose.y,s_.sample.pose.heading);return true;
                }
                braking=false;
            }
        }else{
            l+=std::clamp(o.left-l,-3,3);r+=std::clamp(o.right-r,-3,3);
            if(!s_.port.practiceLineOutput(l,r))return s_.fail("rolling write rejected");
        }
        if(s_.port.now()-began>=timeout)return s_.approachTimeout(measured,path.finalLine,"rolling approach timeout");
        s_.port.delay10();
    }
}
bool Routine::fastPreload(Pose start,Pose wall,Pose stage,Pose measured,double clearance,unsigned timeout){
    State::Operation operation{s_,"fast_preload"};
    if(pros::competition::is_field_control())return s_.fail("fast preload not field qualified");
    if(!ok()||!s_.tick())return false;
    if(!timeout||timeout>(s_.deadline==60000u?5000u:3500u)||!s_.waitStationary(300u))return s_.fail("rolling approach entry");
    FastPreloadPath path(start,wall,stage,measured);
    if(!path.valid||RollingApproach::distance(s_.sample.pose,start)>1.0||
       std::abs(std::remainder(double(s_.sample.pose.heading-start.heading),360.))>4.)return s_.fail("rolling approach start geometry");
    const unsigned began=s_.port.now(), elapsed=began-s_.start;
    const unsigned remaining=elapsed<s_.deadline?s_.deadline-elapsed:0u;
    if(remaining<=350u)return s_.fail("rolling approach deadline budget");
    timeout=std::min(timeout,remaining-250u);
    telemetry::printf("SIMPLE FAST START target=%.3f,%.3f,%.2f budget=%u\n",measured.x,measured.y,measured.heading,timeout);
    int l=0,r=0;bool braking=false,logged=false,holding=false,holdUsed=false,liftIssued=false;
    unsigned wallAt=0;
    unsigned holdStarted=0;
    unsigned lastTrace=began;
    for(;;){
        if(!s_.tick())return false;
        const bool ready=liftIssued&&s_.sample.settled&&
            mechanisms::lift_tolerances::settling(clearance,true).accepts(clearance,s_.sample.lift)&&
            std::abs(s_.sample.lift-clearance)<=4.;
        if(path.finalLine&&!ready){s_.port.practiceLineOutput(0,0);return s_.fail("fast preload clearance lost");}
        // Only one bounded stop-and-wait on missing lift clearance. Never move while waiting.
        if(holding){
            if(!s_.port.practiceLineOutput(0,0))return s_.fail("rolling clearance hold stop rejected");
            if(s_.port.now()-began>=timeout||s_.port.now()-holdStarted>=(s_.deadline==60000u?1000u:500u))return s_.fail("rolling clearance hold expired");
            if(!ready||!s_.port.pinnacleStationary()){s_.port.delay10();continue;}
            holding=false;
            telemetry::printf("SIMPLE FAST CLEARANCE HOLD READY; rechecking actual corridor\n");
        }
        auto o=braking?FinalApproachOutput{true,true,0,0}:path.output(s_.sample.pose,measured,ready);
        if(path.wallComplete&&!liftIssued){
            wallAt=s_.port.now()-began;
            if(!liftTo(clearance,4000))return false;
            liftIssued=true;
            telemetry::printf("SIMPLE FAST WALL HANDOFF ms=%u prior=%d/%d; no zero or native task\n",wallAt,l,r);
        }
        if(!o.valid&&!path.finalLine&&!holdUsed&&std::strcmp(path.failure,"lift not ready at rolling handoff")==0){
            if(!s_.port.practiceLineOutput(0,0))return s_.fail("rolling clearance hold stop rejected");
            l=r=0;holding=holdUsed=true;holdStarted=s_.port.now();
            telemetry::printf("ROLLING CLEARANCE HOLD; waiting at zero output\n");
            s_.port.delay10();continue;
        }
        if(path.finalLine)o=captureOrReject(o,s_.sample.pose,measured,ready);
        if(!o.valid){
            s_.port.practiceLineOutput(0,0);
            const double h=measured.heading*RollingApproach::rad;
            const double dx=measured.x-s_.sample.pose.x,dy=measured.y-s_.sample.pose.y;
            telemetry::printf("SIMPLE FAST REJECT reason=%s line=%d progress=%u forward=%.3f lateral=%.3f xy=%.3f heading=%.2f lift_ready=%d\n",path.failure,path.finalLine,path.progress,dx*std::sin(h)+dy*std::cos(h),dx*std::cos(h)-dy*std::sin(h),std::hypot(dx,dy),std::remainder(double(measured.heading-s_.sample.pose.heading),360.),ready);
            return s_.fail(path.failure);
        }
        if(path.finalLine&&!logged){logged=true;telemetry::printf("SIMPLE FAST FINAL HANDOFF ms=%u x=%.3f y=%.3f h=%.2f prior=%d/%d\n",s_.port.now()-began,s_.sample.pose.x,s_.sample.pose.y,s_.sample.pose.heading,l,r);}
        if(o.arrived||braking){
            l=r=0;
            if(!s_.port.practiceLineOutput(0,0))return s_.fail("rolling stop rejected");
            braking=true;
            if(s_.port.pinnacleStationary()){
                if(finalApproachAccepted(s_.sample.pose,measured)&&
                   std::hypot(s_.sample.pose.x-measured.x,s_.sample.pose.y-measured.y)<=1.0&&
                   std::abs(std::remainder(double(s_.sample.pose.heading-measured.heading),360.))<=4.){
                    telemetry::printf("SIMPLE FAST REACHED ms=%u x=%.3f y=%.3f h=%.2f\n",s_.port.now()-began,s_.sample.pose.x,s_.sample.pose.y,s_.sample.pose.heading);return true;
                }
                braking=false;
            }
        }else{
            l+=std::clamp(o.left-l,-3,3);r+=std::clamp(o.right-r,-3,3);
            if(!s_.port.practiceLineOutput(l,r))return s_.fail("rolling write rejected");
        }
        if(s_.port.now()-lastTrace>=100u){
            lastTrace=s_.port.now();
            telemetry::printf("SIMPLE FAST SAMPLE ms=%u progress=%u wall=%d line=%d lift_ready=%d l=%d r=%d x=%.3f y=%.3f h=%.2f\n",lastTrace-began,path.progress,path.wallComplete,path.finalLine,ready,l,r,s_.sample.pose.x,s_.sample.pose.y,s_.sample.pose.heading);
        }
        if(s_.port.now()-began>=timeout){s_.port.practiceLineOutput(0,0);return s_.fail("fast preload timeout; no recovery drive");}
        s_.port.delay10();
    }
}
bool Routine::verifyApproach(Pose measured){
    // No second drive or mandatory delay. Native moves retain their own closed
    // loop and timeout; a miss is logged and not blindly scored.
    return verifyPose(measured);
}
bool Routine::closeClaw(){
    State::Operation operation{s_,"clamp"};
    if(!waitForLift())return false;
    // Retry readiness, never retry a rejected pneumatic write whose state may be unknown.
    if(!s_.waitStationary(400u))return false;
    if(!waitForLift())return false;
    if(!s_.port.pinnacleStationary()||!s_.port.claw(false))return s_.fail("close requires stationary drive and settled lift");
    return true;
}
bool Routine::openClaw(Pose target,double height){
    State::Operation operation{s_,"release"};
    if(!ok())return false;
    if(!std::isfinite(target.x)||!std::isfinite(target.y)||!std::isfinite(target.heading)||!std::isfinite(height)||height<0||height>400)return s_.fail("invalid release anchor");
    if(!waitForLift()||!s_.waitStationary(400u)||!waitForLift())return false;
    if(std::abs(height-s_.lift_target)>0.01||!s_.port.pinnacleStationary()||
       std::hypot(s_.sample.pose.x-target.x,s_.sample.pose.y-target.y)>1||
       std::abs(std::remainder(double(s_.sample.pose.heading-target.heading),360.0))>4||
       !s_.port.recordedOpen(target,height,true))return s_.fail("release anchor/height/stationarity");
    return true;
}
bool Routine::toggleFor(unsigned ms){
    State::Operation operation{s_,"toggle"};
    if(!ok())return false;
    if(!ms||ms>mechanisms::config::toggle_pulse_ms)return s_.fail("invalid toggle pulse");
    if(!waitForLift()||!s_.port.pinnacleStationary())return s_.fail("toggle requires stopped drive and settled lift");
    if(!s_.port.recordedToggle(mechanisms::config::toggle_power))return s_.fail("toggle start rejected");
    const bool ran=s_.wait(ms);
    const bool stopped=s_.port.recordedToggle(0); // always attempt zero, even on failure
    if(!stopped)return s_.fail("toggle stop rejected");
    return ran;
}
void runPractice(const char* name,Pose start,unsigned deadline,void(*body)(Routine&)){
    runPractice(name,start,deadline,body,false);
}
void runPractice(const char* name,Pose start,unsigned deadline,void(*body)(Routine&),bool fast_lift_trial){
    if(!overlap_mode_ok()||!body||!std::isfinite(start.x)||!std::isfinite(start.y)||!std::isfinite(start.heading)||(deadline!=15000&&deadline!=60000)){
        telemetry::printf("AUTON BLOCK: genuine enabled autonomous, permitted session and surveyed start required\n");return;
    }
    NativePort port(deadline,true,false,!fast_lift_trial,true,fast_lift_trial); // fast trial logs at 50ms; safeguards unchanged
    if(!port.begin()){telemetry::printf("AUTON BLOCK: simple route entry; %s\n",robot::stop_reason());return;}
    Routine::State state{port,robot::competition::active()?robot::competition::started():port.now(),deadline};
    state.home_recovery=fast_lift_trial&&deadline==60000u&&
        std::strcmp(name,"HOME_FULL_T62")==0;
    struct Cleanup{NativePort& port;Routine::State& state;~Cleanup(){port.finish(state.failure);}} cleanup{port,state};
    Routine r(state);
    telemetry::printf("SIMPLE START %s x=%.3f y=%.3f h=%.2f\n",name,start.x,start.y,start.heading);
    if(!port.enableAutomaticToggle()){state.fail("automatic Toggle entry rejected");return;}
    if(!state.tick()||!port.pinnacleStationary()||!port.setPose(start)){state.fail("stationary start rejected");return;}
    // No route command needed. Stay at initial Toggle until target/no-object/timeout/fault.
    while(!port.automaticToggleReady()){
        if(!state.tick())return;
        if(!port.automaticToggleReady())port.delay10();
    }
    telemetry::printf("AUTO TOGGLE STARTUP RELEASE ms=%u\n",port.now()-state.start);
    body(r);
    // Do not leave a moving lift target or unresolved native movement at exit.
    if(r.ok()&&!r.waitForLift())state.fail("final lift unsettled");
    if(r.ok()&&!port.pinnacleStationary())state.fail("final drive not stationary");
    telemetry::printf("SIMPLE END %s result=%s x=%.3f y=%.3f h=%.2f lift=%.2f\n",name,state.failure?state.failure:"native complete; physical validation required",state.sample.pose.x,state.sample.pose.y,state.sample.pose.heading,state.sample.lift);
}

void runCompetitionSession(competition::Profile profile,Pose start,void(*body)(Routine&)){
    const unsigned now=pros::millis();
    if(!body||!competition::begin(profile,now)){
        telemetry::printf("SLOT8 SESSION BLOCK profile=%s: real mode/start/deadline required\n",competition::name(profile));
        return;
    }
    struct EndSession {~EndSession(){competition::end();}} session;
    telemetry::printf("SLOT8 SESSION profile=%s origin=%u limit=%u stop_reserve=%u field=%d switch=%d\n",
        competition::name(profile),competition::started(),competition::limit(),
        competition::cancellation_reserve_ms,int(pros::competition::is_field_control()),
        int(pros::competition::is_competition_switch()));
    // Deliberately retain the measured school fast/practice lift profile,
    // including soft home and existing clearance tolerances. Authorization is
    // supplied by the explicit session above, not by the unrelated field flag
    // that changes the lift constructor and old Pinnacle qualification gates.
    // Existing cleanup revokes and drains BEFORE EndSession destroys authority.
    runPractice(competition::name(profile),start,competition::duration(profile),body,true);
}

void runAutonomous(std::initializer_list<Command> commands){
    NativePort port;
    const auto result=execute(commands.begin(),commands.size(),port);
    if(!result)telemetry::printf("AUTON COMMAND STOP index=%u reason=%s\n",(unsigned)result.command,result.error);
}
void runLiftDriveOverlapDiagnostic(){
    constexpr float distance=24.0f, speed=35.0f;
    constexpr double clearance=280.81;
    constexpr unsigned motion_timeout=4000, lift_timeout=4000;
    telemetry::printf("OVERLAP TEST: UNLOADED; 24in straight max=35; lift 280.81; no claw/toggle; A/disable stops\n");
    if(!overlap_mode_ok()){
        telemetry::printf("OVERLAP BLOCK: disconnect field control; supervised Timed Run only\n");return;
    }
    NativePort port(12000,true);
    if(!port.begin()){telemetry::printf("OVERLAP BLOCK: startup rejected; inspect motor/pose/home health\n");return;}
    const char* failure=nullptr;
    struct Cleanup {NativePort& p;const char*& f;~Cleanup(){p.finish(f);}} cleanup{port,failure};
    Sample sample{};
    const unsigned started=port.now();
    const auto tick=[&](){
        if(!port.service(sample)||!sample.lift_ok||!std::isfinite(sample.lift)||
           !std::isfinite(sample.pose.x)||!std::isfinite(sample.pose.y)||!std::isfinite(sample.pose.heading)){
            failure="overlap service/health";return false;
        }
        return true;
    };
    const auto stationary=[&](){
        if(sample.moving||left_command.load()!=0||right_command.load()!=0)return false;
        for(int p:{6,4,3,2}){
            errno=0;const double rpm=pros::c::motor_get_actual_velocity(p);
            if(errno||!std::isfinite(rpm)){failure="overlap drive feedback";return false;}
            if(std::abs(rpm)>5)return false;
        }
        return true;
    };
    const auto settle_drive=[&](){
        const unsigned start=port.now();unsigned stable=0;bool tracking=false;
        while(port.now()-start<1000u){
            if(!tick())return false;
            const unsigned now=port.now();
            if(stationary()){
                if(!tracking){tracking=true;stable=now;}
                if(now-stable>=200u)return true;
            }else tracking=false;
            if(failure)return false;
            port.delay10();
        }
        failure="overlap drive did not settle";return false;
    };
    if(!tick()||!port.setPose({0,0,0})){if(!failure)failure="overlap pose rejected";return;}
    // Confirm initial home settled before movement. Keep servicing PI/watchdog.
    const unsigned home_start=port.now();
    while(!sample.settled){
        if(port.now()-home_start>=1000u){failure="overlap home not settled";return;}
        port.delay10();if(!tick())return;
    }
    if(std::abs(sample.lift)>4||!settle_drive()){if(!failure)failure="overlap initial home/drive";return;}
    port.stage(101);
    const unsigned drive_start=port.now();
    if(!port.motion(moveToPoint(0,distance,motion_timeout,{.maxSpeed=speed}))){failure="overlap motion rejected";return;}
    bool lift_started=false,drive_done=false,lift_done=false,observed_overlap=false;
    unsigned lift_start=0,drive_elapsed=0,lift_elapsed=0;
    while(!drive_done||!lift_done){
        port.delay10();if(!tick())return;
        const unsigned now=port.now();
        if(!lift_started&&now-drive_start>=250u){
            if(!sample.moving||sample.pose.y<0.1f){failure="overlap no confirmed drive motion";return;}
            port.stage(102);
            if(!port.lift(clearance,lift_timeout)){failure="overlap lift target rejected";return;}
            lift_started=true;lift_start=port.now();
            telemetry::printf("OVERLAP LIFT START ms=%u drive_moving=1\n",lift_start-started);
        }
        if(lift_started&&sample.moving&&sample.lift>5)observed_overlap=true;
        if(!drive_done&&now-drive_start>=100u&&!sample.moving){
            drive_done=true;drive_elapsed=now-drive_start;port.driveExit(101,drive_elapsed);
        }
        if(!drive_done&&now-drive_start>motion_timeout+150u){failure="overlap drive watchdog";return;}
        if(lift_started&&!lift_done&&sample.settled&&std::abs(sample.lift-clearance)<=4){
            lift_done=true;lift_elapsed=now-lift_start;
            telemetry::printf("OVERLAP LIFT SETTLED ms=%u elapsed_ms=%u lift=%.2f\n",now-started,lift_elapsed,sample.lift);
        }
        if(lift_started&&!lift_done&&now-lift_start>lift_timeout+150u){failure="overlap lift watchdog";return;}
        if(drive_done&&!lift_started){failure="overlap drive ended before lift start";return;}
    }
    if(!settle_drive())return;
    if(!sample.settled||std::abs(sample.lift-clearance)>4){failure="overlap clearance lost";return;}
    const double xy=std::hypot(sample.pose.x,sample.pose.y-distance);
    const double heading=std::abs(std::remainder(double(sample.pose.heading),360.0));
    const bool pass=observed_overlap&&xy<=0.75&&heading<=1.0;
    telemetry::printf("OVERLAP RESULT pass=%d observed_overlap=%d drive_ms=%u lift_ms=%u combined_ms=%u x=%.3f y=%.3f h=%.2f xy_error=%.3f lift=%.2f\n",int(pass),int(observed_overlap),drive_elapsed,lift_elapsed,port.now()-drive_start,sample.pose.x,sample.pose.y,sample.pose.heading,xy,sample.lift);
    // No further navigation. Return home only after verified stationary drive.
    port.stage(103);
    if(!port.lift(0,lift_timeout)){failure="overlap lower rejected";return;}
    const unsigned lower_start=port.now();
    do {
        port.delay10();if(!tick())return;
        if(!stationary()){if(!failure)failure="overlap drive movement during lowering";return;}
        if(port.now()-lower_start>lift_timeout+150u){failure="overlap lower watchdog";return;}
    }while(!sample.settled||std::abs(sample.lift)>4);
    telemetry::printf("OVERLAP HOME lift=%.2f total_ms=%u; disable before approaching\n",sample.lift,port.now()-started);
}
void runRecordedPreload(const RecordedPreload& route,const RecordedStack* stack,const RecordedSecondScore* single){
    const bool skills=stack||single;
    telemetry::printf("RECORDED PRELOAD: initial lift, Alliance Goal release and first retreat ONLY; unloaded trial\n");
    if(skills){
        // Mode 6/7 is an explicitly selected skills practice route, not an
        // automatically detected competition format. The controller's timed
        // autonomous mode may set the connected bit. Do not reject that bit.
        // Never run this route in emulated autonomous during driver control.
        const unsigned status=pros::competition::get_status();
        telemetry::printf("SKILLS MODE status=%u connected=%d autonomous=%d disabled=%d standalone=%d\n",
            status,(int)pros::competition::is_connected(),(int)pros::competition::is_autonomous(),
            (int)pros::competition::is_disabled(),(int)standalone_calibration.load());
        if(standalone_calibration.load()||pros::competition::is_disabled()||!pros::competition::is_autonomous()){
            telemetry::printf("SKILLS BLOCK: requires actual enabled autonomous mode\n");return;
        }
        if(stack)telemetry::printf("SKILLS PRACTICE: deadline=60000; UNLOADED ONLY; pickup %.2f substituted for unqualified %.2f\n",stack->pickup,stack->recorded_pickup);
        if(single)telemetry::printf("SECOND SCORE PRACTICE: deadline=60000; UNLOADED ONLY; open height %.2f substituted for unqualified %.2f; grab %.2f substituted for unqualified %.2f\n",single->open_height,single->recorded_open_height,single->grab_height,single->recorded_grab_height);
    }
    NativePort port(skills?recorded_skills_deadline_ms:pinnacle_deadline_ms);
    if(!port.begin()){port.finish("startup rejected");return;}
    const char* failure=nullptr;
    struct Cleanup { NativePort& p; const char*& f; ~Cleanup(){p.finish(f);} } cleanup{port,failure};
    Sample sample{};
    double clearance_guard=0;
    const auto tick=[&](){
        if(!port.service(sample)||!sample.lift_ok||!std::isfinite(sample.lift)||
           !std::isfinite(sample.pose.x)||!std::isfinite(sample.pose.y)||!std::isfinite(sample.pose.heading)){
            failure="recorded preload service";return false;
        }
        if(clearance_guard>0&&sample.lift<clearance_guard-8){failure="recorded preload clearance lost";return false;}
        return true;
    };
    const auto wait=[&](unsigned duration){
        const unsigned start=port.now();
        while(port.now()-start<duration){port.delay10();if(!tick())return false;}
        return true;
    };
    const auto lift=[&](double target,int stage){
        port.stage(stage);
        telemetry::printf("RECORDED LIFT TARGET %.2f\n",target);
        if(!port.lift(target,4000)){failure="recorded lift target rejected";return false;}
        do {port.delay10();if(!tick())return false;} while(!sample.settled);
        if(std::abs(sample.lift-target)>4){failure="recorded lift not settled";return false;}
        return true;
    };
    const auto drive=[&](Command cmd){
        port.stage(cmd.stage_id);const unsigned start=port.now();
        if(!port.motion(cmd)){failure="recorded motion rejected";return false;}
        do {
            port.delay10();if(!tick())return false;
            if(port.now()-start>cmd.timeout+150u&&sample.moving){failure="recorded native watchdog";return false;}
        }while(port.now()-start<100u||sample.moving);
        port.driveExit(cmd.stage_id,port.now()-start);return true;
    };
    if(!tick())return;
    if(!port.setPose({0,0,0})||!port.claw(false)){failure="recorded start rejected";return;}
    // Recorded Toggle precedes first lift and drive. No overlapping claw actions.
    if(route.toggle_ms){
        if(route.toggle_ms>395u){failure="recorded toggle duration invalid";return;}
        port.stage(15);
        const unsigned start=port.now();
        telemetry::printf("RECORDED TOGGLE START cmd=127 duration=%u\n",route.toggle_ms);
        while(port.now()-start<route.toggle_ms){
            if(!port.recordedToggle(127)){failure="recorded toggle health/write";return;}
            port.delay10();if(!tick())return;
        }
        if(!port.recordedToggle(0)){failure="recorded toggle stop";return;}
        telemetry::printf("RECORDED TOGGLE STOP\n");
    }
    if(!lift(route.clearance,11))return;
    clearance_guard=route.clearance;
    if(!drive(moveToPoint(route.clear,1800,{.maxSpeed=float(route.clear_speed)}).stage(4)))return;
    if(!drive(turnToHeading(route.goal.heading,1800,{.maxSpeed=route.turn_speed}).stage(5)))return;
    // Straight approach along the final recorded heading; no new Boomerang offset.
    if(!drive(moveToPoint(route.goal,2500,{.maxSpeed=float(route.approach_speed)}).stage(9)))return;
    double xy=std::hypot(sample.pose.x-route.goal.x,sample.pose.y-route.goal.y);
    telemetry::printf("RECORDED GOAL RESULT xy_error=%.3f heading_error=%.2f\n",xy,std::abs(std::remainder(sample.pose.heading-route.goal.heading,360.0f)));
    if(xy>1 && single){
        // Mode 7 is an UNLOADED open-field diagnostic only. Correct one
        // ordinary pose miss without blocking the rest of the route.
        const float bearing=float(std::atan2(route.goal.x-sample.pose.x,route.goal.y-sample.pose.y)*180.0/3.14159265358979323846);
        const bool forward=std::abs(std::remainder(bearing-sample.pose.heading,360.0f))<=90.0f;
        const float aim=bearing+(forward?0.0f:180.0f);
        telemetry::printf("SECOND SCORE PRELOAD CORRECTION xy=%.3f forward=%d\n",xy,(int)forward);
        if(std::abs(std::remainder(aim-sample.pose.heading,360.0f))>3.0f){
            if(!drive(turnToHeading(aim,1800,{.maxSpeed=route.turn_speed,.minSpeed=18,.earlyExitRange=3.0f}).stage(109)))return;
        }
        if(!tick())return;
        xy=std::hypot(sample.pose.x-route.goal.x,sample.pose.y-route.goal.y);
        if(xy>0.5){
            const float live_bearing=float(std::atan2(route.goal.x-sample.pose.x,route.goal.y-sample.pose.y)*180.0/3.14159265358979323846)+(forward?0.0f:180.0f);
            if(std::abs(std::remainder(live_bearing-sample.pose.heading,360.0f))<=25.0f){
                if(!drive(moveToPoint(route.goal,2500,{.forwards=forward,.maxSpeed=float(route.clear_speed)}).stage(209)))return;
            }else telemetry::printf("SECOND SCORE PRELOAD CORRECTION WARNING: bearing off; skipping translation\n");
        }
        if(!tick())return;
        xy=std::hypot(sample.pose.x-route.goal.x,sample.pose.y-route.goal.y);
        telemetry::printf("SECOND SCORE PRELOAD RESIDUAL xy=%.3f%s\n",xy,xy>1.0?" WARNING; continuing unloaded":"");
    }
    if(xy>1&&!single){telemetry::printf("RECORDED PRELOAD SKIPPED: scoring position missed; no lower/release/retreat\n");if(skills)failure="preload missed; second segment not started";return;}
    clearance_guard=0;
    if(!lift(route.score,2))return;
    port.stage(3);if(!wait(200))return;
    if(!port.recordedOpen(route.goal,route.score,!single)){failure="recorded release rejected";return;}
    if(!wait(200))return;
    clearance_guard=route.score;
    if(!drive(moveToPoint(route.retreat,2200,{.forwards=false,.maxSpeed=float(route.reverse_speed)}).stage(13)))return;
    if(!port.claw(false)){failure="recorded final close rejected";return;}
    port.stage(14);
    telemetry::printf("RECORDED PRELOAD COMPLETE x=%.3f y=%.3f h=%.2f lift=%.2f; physical scoring unverified\n",sample.pose.x,sample.pose.y,sample.pose.heading,sample.lift);
    if(!skills)return; // exact legacy Segment 1 remains available in Mode 5.
    // One owner/session and one odometry origin for both segments.
    const int turn_speed=single?single->turn_speed:stack->turn_speed;
    // Unloaded, open-field skills diagnostic: pose misses are logged, not faults.
    // Hardware, lift clearance, ownership, deadline and stopped-drive requirements
    // remain mandatory. Never use this warning-only path for loaded scoring.
    const auto error=[&](Pose p){return std::hypot(sample.pose.x-p.x,sample.pose.y-p.y);};
    const auto angle_error=[&](float h){return std::abs(std::remainder(sample.pose.heading-h,360.0f));};
    const auto check=[&](Pose p,const char* label){
        if(!tick())return false;
        if(sample.moving){failure="stack motion still active";return false;}
        const double e=error(p), h=angle_error(p.heading);
        telemetry::printf("STACK CHECK %s xy=%.3f heading=%.2f%s\n",label,e,h,
            (e>1.0||h>8.0)?" WARNING; continuing unloaded":"");
        return true;
    };
    const auto turn=[&](float heading,int stage){
        if(!tick())return false;
        if(angle_error(heading)<=3.0f)return true;
        // Stage 22 stalled at +/-13 with zero RPM. A small local floor and
        // bounded early exit avoid waiting for a turn that cannot overcome stiction.
        return drive(turnToHeading(heading,1800,{.maxSpeed=turn_speed,.minSpeed=18,.earlyExitRange=3.0f}).stage(stage));
    };
    const auto point=[&](Pose p,bool forward,int speed,int stage,double tolerance=1.0){
        // Recalculate the bearing after every completed turn: measured XY can
        // shift during a turn. Never blindly drive along the previous heading.
        for(int attempt=0;attempt<2;++attempt){
            if(!tick())return false;
            if(error(p)<=tolerance)return true;
            const auto bearing=[&](){return float(std::atan2(p.x-sample.pose.x,p.y-sample.pose.y)*180.0/3.14159265358979323846)+(forward?0.0f:180.0f);};
            const float h=bearing();
            telemetry::printf("STACK LEG stage=%d attempt=%d target=(%.3f,%.3f) bearing=%.2f forward=%d\n",stage,attempt+1,p.x,p.y,h,(int)forward);
            if(!turn(h,stage+100))return false;
            if(!tick())return false;
            if(error(p)<=tolerance)return true;
            // One additional bearing correction if turn displacement changes aim.
            if(angle_error(bearing())>12.0f&&!turn(bearing(),stage+200))return false;
            if(!tick())return false;
            if(error(p)<=tolerance)return true;
            if(angle_error(bearing())>25.0f){
                telemetry::printf("STACK LEG WARNING stage=%d bearing still off %.2f; skip this attempt\n",stage,angle_error(bearing()));
                continue;
            }
            if(!drive(moveToPoint(p,2500,{.forwards=forward,.maxSpeed=float(speed)}).stage(stage)))return false;
            if(!tick())return false;
            if(error(p)<=tolerance)return true;
            telemetry::printf("STACK POINT RESIDUAL stage=%d attempt=%d xy=%.3f\n",stage,attempt+1,error(p));
        }
        telemetry::printf("STACK LEG FINAL RESIDUAL stage=%d xy=%.3f tolerance=%.3f; continuing unloaded\n",stage,error(p),tolerance);
        return true; // bounded diagnostic correction, no endless retry/pose abort
    };
    const auto approach=[&](Pose p,bool forward,int speed,int stage,int heading_stage,const char* label){
        if(!point(p,forward,speed,stage)||!turn(p.heading,heading_stage))return false;
        return check(p,label);
    };
    if(single){
        const auto& n=*single;
        telemetry::printf("SECOND SCORE RERECORD START: inferred initial approach; unloaded only; odometry unchanged\n");
        clearance_guard=0;
        port.enableSecondScoreHomeHold();
        if(!lift(n.open_height,40)||!wait(300))return;
        // Missing initial recording: use current-pose bearing, not an invented R2 #1.
        if(!point(n.open,true,n.approach_speed,42,0.5)||!turn(n.open.heading,43)||!check(n.open,"second claw open alignment"))return;
        if(!port.recordedOpen(n.open,n.open_height,false)){failure="second open hardware/lift/motion rejected";return;}
        if(!wait(200))return;
        if(n.grab_height!=n.open_height&&!lift(n.grab_height,44))return;
        // Short, near-straight 1.69 inch pickup. Use bounded point correction
        // instead of the prior stalled boomerang; preserve the measured heading.
        if(!point(n.grab,true,35,45,0.5)||!turn(n.grab.heading,44)||!check(n.grab,"second grab alignment"))return;
        if(!port.claw(false)){failure="second close rejected";return;}
        if(!wait(200)||!tick())return;
        telemetry::printf("SECOND GRAB POSE x=%.3f y=%.3f h=%.2f lift=%.2f\n",sample.pose.x,sample.pose.y,sample.pose.heading,sample.lift);
        // R2 #3 shows raise in place, not a separate advance.
        if(!lift(n.clearance,49))return;
        clearance_guard=n.clearance;
        if(!turn(n.turn_pose.heading,48)||!check(n.turn_pose,"second goal-facing turn"))return;
        if(!point(n.return_stage,true,35,50,0.5)||!check(n.return_stage,"second return intermediate"))return;
        if(!point(n.goal,true,35,54,0.5)||!turn(n.goal.heading,51)||!check(n.goal,"second goal alignment"))return;
        clearance_guard=0;
        if(!lift(n.score,52)||!wait(200)||!check(n.release,"second release pose"))return;
        if(!port.recordedOpen(n.release,n.score,false)){failure="second score hardware/lift/motion rejected";return;}
        if(!wait(200))return;
        port.stage(53);
        telemetry::printf("SECOND SCORE COMPLETE x=%.3f y=%.3f h=%.2f lift=%.2f; stopped after release; physical scoring unverified\n",sample.pose.x,sample.pose.y,sample.pose.heading,sample.lift);
        return;
    }
    const auto& s=*stack;
    telemetry::printf("STACK START: UNLOADED OPEN FIELD ONLY, odometry unchanged; pose warnings do not abort\n");
    if(!check(route.retreat,"preload retreat"))return;
    clearance_guard=0;
    if(!lift(s.pickup,20))return;
    if(!approach(s.open,true,s.approach_speed,21,22,"stack open alignment"))return;
    if(!port.recordedOpen(s.open,s.pickup,false)){failure="stack open hardware/lift/motion rejected";return;}
    if(!wait(200))return;
    // Pickup is a pose, not a point followed by a turn: the latter shifted
    // the measured position by over an inch in the previous unloaded trial.
    // Keep the original authored target and speed; tune lead locally only.
    telemetry::printf("STACK PICKUP POSE target=(%.3f,%.3f,%.2f) lead=0.30 maxSpeed=%d\n",
        s.grab.x,s.grab.y,s.grab.heading,s.approach_speed);
    if(!drive(moveToPose(s.grab,3000,{.forwards=true,.lead=0.30f,
        .maxSpeed=float(s.approach_speed),.minSpeed=0,.earlyExitRange=0}).stage(23)))return;
    if(!check(s.grab,"stack grab alignment"))return;
    if(!port.claw(false)){failure="stack close rejected";return;}
    if(!tick())return;
    telemetry::printf("STACK GRAB POSE x=%.3f y=%.3f h=%.2f lift=%.2f\n",
        sample.pose.x,sample.pose.y,sample.pose.heading,sample.lift);
    if(!wait(200))return;
    telemetry::printf("STACK GRAB COMMAND COMPLETE (unloaded)\n");
    // Recorded stack was backed out before raising; preserve clearance sequence.
    if(!point(s.retreat,false,s.reverse_speed,24)||!check(s.retreat,"stack retreat"))return;
    if(!lift(s.carry,25))return;
    clearance_guard=s.carry;
    if(!turn(s.retreat.heading,26))return;
    // Keep the recorded detour; all translation legs now align to live bearing.
    if(!approach(s.align_forward,true,s.approach_speed,27,35,"stack detour forward"))return;
    if(!point(s.align_reverse,false,s.reverse_speed,28)||!check(s.align_reverse,"stack detour reverse"))return;
    if(!turn(s.staging.heading,29))return;
    if(!approach(s.goal,true,s.approach_speed,30,31,"stack goal alignment"))return;
    clearance_guard=0;
    if(!lift(s.score,32)||!wait(200))return;
    if(!check(s.release,"stack release pose"))return;
    if(!port.recordedOpen(s.release,s.score,false)){failure="stack score hardware/lift/motion rejected";return;}
    if(!wait(200))return;
    port.stage(33);
    telemetry::printf("STACK PRACTICE COMPLETE x=%.3f y=%.3f h=%.2f lift=%.2f; NO physical scoring qualification\n",sample.pose.x,sample.pose.y,sample.pose.heading,sample.lift);

}

}

namespace robot::pinnacle { void runConfigured(){robot::auton::runConfiguredPinnacle();} }


