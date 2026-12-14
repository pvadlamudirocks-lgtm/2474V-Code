#include "main.h"
#include "commissioning_runtime.hpp"
#include "robot_config.hpp"
#include "runtime_interlock.hpp"
#include "imu_readiness.hpp"
#include "commissioning_drive_policy.hpp"
#include "driver_control.hpp"
#include "driver_heading_hold.hpp"
#include "drive_diagnostics.hpp"
#include "commissioning_6c.hpp"
#include "phase6e1.hpp"
#include "autons.hpp"
#include "native_pid_trace.hpp"
#include "native_output_guard.hpp"
#include "native_motion_lemlib.hpp"
#include "pros/motors.h"
#include "anti_tip_monitor.hpp"
#include "pitch_recovery.hpp"
#include "mechanisms_pros_adapter.hpp"
#include "lemlib/chassis/odom.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/device.h"
#include "pros/error.h"
#include "pros/imu.hpp"
#include "pros/rtos.h"
#include "pros/imu.h"
#include "pros/rotation.h"
#include "pros/screen.hpp"
#include "pros/rtos.hpp"
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdio>

namespace robot::commissioning {
namespace {
namespace r=robot_config;
namespace n=robot::navigation;
using integration::OutputInterlock;
using integration::OutputLock;
using Fault=OutputInterlock::Fault;
static_assert(!r::navigation_enabled && !r::lateral_pid_tuned && !r::angular_pid_tuned);
static_assert(!LiveRecovery::active_enabled, "Phase 6A: live recovery must remain disabled");
static_assert(r::drive::track_width_in.has_value() && r::odometry::vertical_offset_in.has_value() && r::odometry::horizontal_offset_in.has_value());
static_assert(r::odometry::vertical_reversed==false && r::odometry::horizontal_reversed==false);
constexpr int physical(int p){return p<0?-p:p;}
bool present(int p,pros::c::v5_device_e_t type){errno=0;auto a=pros::c::get_plugged_type(physical(p));return !errno&&a==type;}
bool drive_present(){for(auto p:r::drive::left_ports)if(!present(p,pros::c::E_DEVICE_MOTOR))return false;for(auto p:r::drive::right_ports)if(!present(p,pros::c::E_DEVICE_MOTOR))return false;return true;}
phase6e1::AutonomousRequest auton_request;
bool enabled_auton(){return !pros::competition::is_disabled()&&pros::competition::is_autonomous();}
bool mode_ok(){return !pros::competition::is_disabled()&&!pros::competition::is_autonomous();}
bool imu_ok(double* heading=nullptr){
    if(!present(r::odometry::imu_port,pros::c::E_DEVICE_IMU))return false;
    errno=0;const auto status=pros::c::imu_get_status(r::odometry::imu_port);
    if(errno||!imu_status_ready(static_cast<unsigned>(status)))return false;
    errno=0;const double h=pros::c::imu_get_rotation(r::odometry::imu_port);
    if(errno||!std::isfinite(h))return false;
    if(heading)*heading=h;
    return true;
}
bool tracker_ok(int p){if(!present(p,pros::c::E_DEVICE_ROTATION))return false;errno=0;auto v=pros::c::rotation_get_position(p);return !errno&&v!=PROS_ERR;}
bool sensors_ok(){return tracker_ok(r::odometry::vertical_port)&&tracker_ok(r::odometry::horizontal_port)&&imu_ok();}
// Discovery accepts a real, already-calibrating IMU without requiring a rotation
// reading that PROS intentionally rejects during calibration. Reuse only a
// calibration whose flag we actually observed after this service started.
// Operator prerequisite: robot stationary from before power-on through READY.
bool observe_imu(bool& observed_calibration){
    if(!present(r::odometry::imu_port,pros::c::E_DEVICE_IMU))return false;
    errno=0;const auto raw=static_cast<unsigned>(pros::c::imu_get_status(r::odometry::imu_port));
    if(errno||raw>=0xffu)return false;
    if(raw&1u){observed_calibration=true;return true;}
    return imu_ok();
}
bool discover_devices(bool& observed_calibration){
    const auto start=pros::millis();unsigned stable=0;
    while(pros::millis()-start<8000u&&stable<5){
        const bool im=observe_imu(observed_calibration);
        if(!im)observed_calibration=false; // do not reuse a calibration across invalid IMU discovery
        stable=drive_present()&&tracker_ok(r::odometry::vertical_port)&&tracker_ok(r::odometry::horizontal_port)&&im?stable+1:0;
        if(stable<5)pros::delay(50);
    }
    return stable>=5;
}

// Use the already migrated, source-audited Phase 2B EZ driver math.
// The existing commissioning owner remains the only writer. Rebase hold targets
// on each safety re-enable; never tare encoders or change LemLib tracker units.
namespace legacy = robot::driver;
class DirectDrivePolicy {
public:
    std::optional<DriveOutput> step(DriveInput in, bool up_edge, legacy::Feedback fb, std::uint32_t now) {
        if(!in.valid||!in.allowed||in.held||in.forward< -127||in.forward>127||in.turn< -127||in.turn>127){reset();return DriveOutput{};}
        const bool neutral=std::abs(in.forward)<=5&&std::abs(in.turn)<=5;
        if(!ready_){
            if(!neutral)return DriveOutput{};
            // Explicit commissioning of the nominal blue-count conversion, not
            // a claim that the old firmware's actual encoder scale was measured.
            if(!control_.begin(fb,now,true))return std::nullopt;
            ready_=true;
        }
        const auto cmd=control_.step({in.forward,in.turn,up_edge},fb,now);
        if(!cmd)return std::nullopt;
        return DriveOutput{legacy::command_to_mv(cmd->left),legacy::command_to_mv(cmd->right),true};
    }
    bool rebase(legacy::Feedback fb,std::uint32_t now){
        const bool was_coast=coast();
        if(!control_.begin(fb,now,true))return false;
        ready_=true;
        if(was_coast&&!control_.step({0,0,true},fb,now))return false;
        return true;
    }
    bool coast() const{return ready_&&control_.brake()==legacy::Brake::coast;}
    void reset(){ready_=false;control_=legacy::Control{};}
private:
    bool ready_=false;
    legacy::Control control_{};
};
// All mechanism commands are issued under the same OutputLock as drive.
// The watchdog uses only raw zero calls under that lock, never state-machine calls.
namespace mech=robot::mechanisms;
namespace mc=robot_config::mechanisms;
class GuardedMechanismHardware final: public mech::Hardware {
public:
    GuardedMechanismHardware(mech::ProsHardware& raw,OutputInterlock& gate):raw_(raw),gate_(gate){}
    mech::Mode mode() override {return gate_.permitted()&&mode_ok()?mech::Mode::driver:mech::Mode::disabled;}
    bool healthy() override{return raw_.healthy();}
    double lift_position() override{return raw_.lift_position();}
    bool prepare_lift() override{return config_permitted()&&raw_.prepare_lift()&&config_permitted();}
    bool reset_lift_position() override{return config_permitted()&&raw_.reset_lift_position()&&config_permitted();}
    bool write_lift(mech::LiftOutput o) override{
        if(o.value&&!permitted()){raw_.write_lift({});return false;}
        if(o.value)lift_active.store(true);
        const bool ok=raw_.write_lift(o);
        if(!ok||(o.value&&!permitted())){if(raw_.write_lift({}))lift_active.store(false);return false;}
        if(!o.value)lift_active.store(false);
        return true;
    }
    bool write_toggle(int c) override{
        if(c&&!permitted()){raw_.write_toggle(0);return false;}
        if(c)toggle_active.store(true);
        const bool ok=raw_.write_toggle(c);
        if(!ok||(c&&!permitted())){if(raw_.write_toggle(0))toggle_active.store(false);return false;}
        if(!c)toggle_active.store(false);
        return true;
    }
    bool write_claw(bool open) override{const bool allowed=permitted()||(startup_config_&&!open&&gate_.permitted());return allowed&&raw_.write_claw(open)&&(permitted()||(startup_config_&&!open&&gate_.permitted()));}
    // Startup-only authorization for zero/configuration and the legacy close command.
    // Does not authorize nonzero motor output, even when disabled.
    bool startup_initialize(mech::Mechanisms& m,std::uint32_t now){
        if(!gate_.permitted())return false;
        startup_config_=true;const bool ok=m.initialize_driver_commissioning_once(true,now);startup_config_=false;return ok&&gate_.permitted();
    }
    bool zero_raw(){const bool l=raw_.write_lift({}),t=raw_.write_toggle(0);if(l)lift_active.store(false);if(t)toggle_active.store(false);return l&&t;}
    bool active()const{return lift_active.load()||toggle_active.load();}
private:
    bool permitted(){return gate_.permitted()&&mode_ok();}
    bool config_permitted(){return permitted()||(startup_config_&&gate_.permitted());}
    bool startup_config_=false;
    mech::ProsHardware& raw_;OutputInterlock& gate_;
    std::atomic<bool> lift_active{false},toggle_active{false};
};
// Driver-only runtime: no native motion worker or autonomous writer is instantiated.
class Runtime {
public:
    pros::MotorGroup left{{r::drive::left_ports[0],r::drive::left_ports[1]},r::drive::cartridge};
    pros::MotorGroup right{{r::drive::right_ports[0],r::drive::right_ports[1]},r::drive::cartridge};
    pros::Imu imu{r::odometry::imu_port};
    pros::Rotation vertical{r::odometry::vertical_port},horizontal{r::odometry::horizontal_port};
    lemlib::TrackingWheel v{&vertical,r::odometry::vertical_diameter_in,*r::odometry::vertical_offset_in,r::odometry::tracker_ratio};
    lemlib::TrackingWheel h{&horizontal,r::odometry::horizontal_diameter_in,*r::odometry::horizontal_offset_in,r::odometry::tracker_ratio};
    lemlib::TrackingWheel fallback{&right,r::drive::wheel_diameter_in,*r::drive::track_width_in/2,r::drive::wheel_rpm};
    // horizontalDrift unused by odometry; placeholder 0 is NOT tuned and no Chassis motion exists.
    lemlib::Drivetrain drive{&left,&right,*r::drive::track_width_in,r::drive::wheel_diameter_in,r::drive::wheel_rpm,0};
    pros::Controller controller{pros::E_CONTROLLER_MASTER};
    OutputInterlock gate;
    DirectDrivePolicy policy;
    phase6c::BenchPulse bench_pulse;
    phase6e1::Metrics native_metrics;
    phase6e1::MotorFaultBaseline native_fault_baseline;
    PidTrace native_lateral_trace,native_angular_trace;
    int native_block_port=0,native_block_errno=0;
    unsigned native_block_faults=0,native_reason=0;
    HeadingHold heading_hold;
    AntiTipMonitor anti_tip;
    LiveRecovery pitch_recovery;
    bool recovery_was_owning=false;
    static_assert(!AntiTipMonitor::intervention_enabled);
    pros::Motor lift_top{mc::lift_top.port,mc::lift_top.cartridge},lift_left{mc::lift_left.port,mc::lift_left.cartridge},lift_right{mc::lift_right.port,mc::lift_right.cartridge};
    pros::Motor toggle{-mc::toggle.port,mc::toggle.cartridge};
    pros::Rotation lift_sensor{mc::lift_rotation_port};
    mech::ProsHardware raw_mech{lift_top,lift_left,lift_right,lift_sensor,toggle};
    GuardedMechanismHardware mech_hw{raw_mech,gate};
    mech::Mechanisms mechanisms{mech_hw};
    bool mech_initialized=false,mech_session=false,prev_r1=false,prev_down=false;
    struct Buttons {bool valid=false,l1=false,l2=false,down=false,r1=false,b=false,x=false;
        bool neutral()const{return !l1&&!l2&&!down&&!r1&&!b&&!x;}
    };
    std::atomic<bool> watchdog_ready{false};
    std::atomic<bool> zero_ack{false};
    std::atomic<bool> output_active{false};
    // Staged synchronous native commissioning. Only the existing owner may
    // update/read native odometry or bind the native guard. No second odom task.
    std::atomic<bool> native_active{false};
    std::atomic<bool> native_cancel{false};
    pros::task_t native_owner=nullptr;
    bool native_seen_disabled=false,native_attempted=false,shadow_armed=false;
    unsigned native_state=0,native_fault=0,native_start=0,native_elapsed=0,native_last_sample=0;
    int native_l=0,native_r=0;
    std::optional<lemlib::Chassis> native_chassis;
    // Shadow-only first-failure capture. Only the synchronous owner records it;
    // no serial prints or extra controller reads on the command path.
    const char* shadow_denial=nullptr;
    int shadow_denial_value=0,shadow_denial_errno=0;
    unsigned shadow_denial_ms=0,shadow_denial_gate=0;
    bool shadow_reject(const char* condition,int value,int error){
        if constexpr(phase6c::shadow||phase6c::powered){
            if(native_active.load() && native_owner==pros::c::task_get_current() && !shadow_denial){
                shadow_denial=condition;shadow_denial_value=value;shadow_denial_errno=error;
                shadow_denial_ms=pros::millis()-native_start;
                shadow_denial_gate=static_cast<unsigned>(gate.fault());
            }
        }
        errno=error;return false;
    }
    bool shadow_input(bool held){
        if(!mode_ok())return shadow_reject("competition_mode",0,errno);
        errno=0;const auto c=controller.is_connected();if(errno||(c!=1&&c!=2))return shadow_reject("connection",c,errno);
        errno=0;const auto a=controller.get_digital(pros::E_CONTROLLER_DIGITAL_A);if(errno||a!=0)return shadow_reject("A",a,errno);
        errno=0;const auto b=controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);if(errno||b!=static_cast<int>(held))return shadow_reject("R2",b,errno);
        errno=0;const auto y=controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);if(errno||y< -5||y>5)return shadow_reject("left_y",y,errno);
        errno=0;const auto x=controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);if(errno||x< -5||x>5)return shadow_reject("right_x",x,errno);
        return true;
    }
    bool powered_input(){
        if(!auton_request.authorized(enabled_auton()))return shadow_reject("auton_mode_or_request",0,0);
        errno=0;const auto conn=controller.is_connected();if(errno||(conn!=1&&conn!=2))return shadow_reject("connection",conn,errno);
        errno=0;const auto a=controller.get_digital(pros::E_CONTROLLER_DIGITAL_A);if(errno||a!=0)return shadow_reject("A",a,errno);
        errno=0;const auto y=controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);if(errno||y< -5||y>5)return shadow_reject("left_y",y,errno);
        errno=0;const auto x=controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);if(errno||x< -5||x>5)return shadow_reject("right_x",x,errno);
        for(auto button:{pros::E_CONTROLLER_DIGITAL_L1,pros::E_CONTROLLER_DIGITAL_L2,
                         pros::E_CONTROLLER_DIGITAL_R1,pros::E_CONTROLLER_DIGITAL_DOWN,
                         pros::E_CONTROLLER_DIGITAL_B,pros::E_CONTROLLER_DIGITAL_X,
                         pros::E_CONTROLLER_DIGITAL_Y,pros::E_CONTROLLER_DIGITAL_UP}){
            errno=0;const int value=controller.get_digital(button);
            if(errno||value!=0)return shadow_reject("non_test_button",value,errno);
        }
        return auton_request.authorized(enabled_auton());
    }
    bool native_mode_ok(){
        if constexpr(phase6c::powered)return powered_input();
        if constexpr(phase6c::shadow)return shadow_input(true);
        return !pros::competition::is_disabled()&&pros::competition::is_autonomous();
    }
    bool output_mode_ok(){return native_active.load()?native_mode_ok():mode_ok();}
    bool native_motor_health(){
        for(int port:{6,4,3,2}){
            errno=0;const auto f=pros::c::motor_get_faults(port);const int fe=errno;
            if(!native_fault_baseline.check(port,f,fe,phase6c::powered&&phase6c::p23_baseline,!native_active.load())){native_block_port=port;native_block_faults=f;native_block_errno=fe;native_reason=1;return false;}
            errno=0;const auto t=pros::c::motor_get_temperature(port);if(errno||!std::isfinite(t)||t<0||t>=50){native_block_port=port;native_block_errno=errno;native_reason=2;return false;}
            errno=0;const auto a=pros::c::motor_get_current_draw(port);if(errno||a<0||a>2000){native_block_port=port;native_block_errno=errno;native_reason=3;return false;}
        }
        errno=0;const auto p=raw_mech.lift_position();const bool ok=!errno&&std::isfinite(p)&&std::abs(p)<=3.0;if(!ok){native_reason=4;native_block_errno=errno;}return ok;
    }
    void fill_native_diagnostics(diagnostics::Frame& f){
        f.native_state=native_state;f.native_fault=native_fault;
        f.native_elapsed=native_active.load()?pros::millis()-native_start:native_elapsed;
        f.native_reason=native_reason;f.native_block_port=native_block_port;
        f.native_block_faults=native_block_faults;f.native_block_errno=native_block_errno;
        f.native_x=native_metrics.valid?native_metrics.x:NAN;f.native_y=native_metrics.valid?native_metrics.y:NAN;f.native_heading=native_metrics.valid?native_metrics.heading:NAN;
        f.native_error=native_metrics.valid?native_metrics.error:NAN;
        f.native_heading_error=native_metrics.valid?native_metrics.heading_error:NAN;
        f.native_settled=native_metrics.settled;f.native_settle_ms=native_metrics.settled_ms;
        f.native_pid_samples=native_lateral_trace.samples;
        f.native_lat_error=native_lateral_trace.error;f.native_lat_p=native_lateral_trace.p;
        f.native_lat_i=native_lateral_trace.i;f.native_lat_d=native_lateral_trace.d;
        f.native_lat_raw=native_lateral_trace.raw_reconstructed;
        f.native_ang_error=native_angular_trace.error;f.native_ang_p=native_angular_trace.p;
        f.native_ang_i=native_angular_trace.i;f.native_ang_d=native_angular_trace.d;
        f.native_ang_raw=native_angular_trace.raw_reconstructed;
    }
    class NativeEnvironment final:public n::OutputEnvironment {
    public:
        explicit NativeEnvironment(Runtime& rt):rt_(rt){}
        bool owns_output() override{return rt_.native_active.load()&&rt_.native_owner==pros::c::task_get_current();}
        std::uint32_t now_ms() override{return pros::millis();}
        bool autonomous_enabled() override{
            if(!rt_.gate.permitted())return rt_.shadow_reject("interlock",static_cast<int>(rt_.gate.fault()),0);
            return rt_.native_mode_ok();
        }
        bool healthy() override{
            if(!owns_output()||!autonomous_enabled())return false;
            const auto now=pros::millis();
            // The hook may be called several times per iteration; update once
            // per ~10 ms on this same task, never from the observer/watchdog.
            if(now-rt_.native_last_sample>=10u){
                if(!rt_.healthy())return false;
                if constexpr(!phase6c::shadow){if(!rt_.native_motor_health())return false;}
                lemlib::update();const auto p=lemlib::getPose();
                if(!n::finite({p.x,p.y,p.theta}))return false;
                rt_.native_last_sample=now;rt_.native_metrics.sample(p.x,p.y,p.theta,now);
                diagnostics::Frame f{};f.ms=now;f.valid=1|4;f.x=p.x;f.y=p.y;f.heading=p.theta;
                f.request_l=rt_.native_l;f.request_r=rt_.native_r;f.native_state=rt_.native_state;
                f.native_elapsed=now-rt_.native_start;f.fault=static_cast<unsigned>(rt_.gate.fault());
                rt_.fill_native_diagnostics(f);diagnostics::publish(f);rt_.gate.heartbeat(pros::millis());
            }
            return autonomous_enabled();
        }
        bool move(n::Side side,int cmd) override{
            OutputLock lock(rt_.gate);
            if(!lock||!owns_output()||!autonomous_enabled()||std::abs(cmd)>30)return false;
            const auto idx=side==n::Side::left?0u:1u;
            // Use the native [-127,127] command through the existing voltage
            // conversion/output owner. Diagnostic L/R are requested mV.
            const int mv=legacy::command_to_mv(cmd);
            if constexpr(phase6c::powered){
                if(idx==0){rt_.native_lateral_trace.sample(rt_.native_chassis->lateralPID);
                           rt_.native_angular_trace.sample(rt_.native_chassis->angularPID);}
            }
            if constexpr(phase6c::shadow){
                // Actual native algorithm executes, but the only physical write is zero.
                if(!rt_.diagnostic_write(idx,0)){rt_.gate.trip(Fault::write);return false;}
            }else{
                rt_.output_active.store(true);
                if(!rt_.diagnostic_write(idx,mv)){rt_.gate.trip(Fault::write);return false;}
            }
            (idx==0?rt_.native_l:rt_.native_r)=mv;
            return autonomous_enabled();
        }
        bool zero(n::Side side) override{
            OutputLock lock(rt_.gate);if(!lock||!owns_output())return false;
            const auto idx=side==n::Side::left?0u:1u;
            const bool ok=rt_.diagnostic_write(idx,0);
            if(ok)(idx==0?rt_.native_l:rt_.native_r)=0;
            else rt_.gate.trip(Fault::write);
            return ok;
        }
    private:Runtime& rt_;
    } native_env{*this};
    // Persistent lifetime even if unbinding unexpectedly fails. A failed
    // stop/bind/return latches the runtime and never gives driver ownership.
    std::optional<n::NativeOutputGuard> native_guard;
    bool initialized=false;
    std::atomic<const char*> current_stage{"startup"}, first_fault_stage{nullptr};
    std::uint32_t last_tick_ms=0,tick_gap_ms=0;
    void record_fault_stage(const char* stage){const char* expected=nullptr;first_fault_stage.compare_exchange_strong(expected,stage);}
    bool coast_applied=false,brake_known=true; // guarded by OutputLock; setup is before the gate is armed
    bool set_coast_locked(bool coast){
        if(brake_known&&coast==coast_applied)return true;
        const auto mode=coast?pros::MotorBrake::coast:pros::MotorBrake::brake;
        errno=0;const bool l=left.set_brake_mode_all(mode)==PROS_SUCCESS&&!errno;
        errno=0;const bool rr=right.set_brake_mode_all(mode)==PROS_SUCCESS&&!errno;
        brake_known=l&&rr;if(brake_known)coast_applied=coast;
        return l&&rr;
    }
    // Observe return values of the original group calls; no extra device access.
    bool diagnostic_write(unsigned side, int mv){
        if constexpr(phase6c::shadow){if(mv!=0){gate.trip(Fault::write);return false;}}
        errno=0;const int result=(side==0?left:right).move_voltage(mv);const int error=errno;
        diagnostics::command(side,mv,result,error);errno=error;
        return result==PROS_SUCCESS&&!error;
    }
    bool zero_locked(){const bool l=diagnostic_write(0,0);const bool rr=diagnostic_write(1,0);if(l&&rr)output_active.store(false);return l&&rr;}
    bool zero(){OutputLock lock(gate);if(!lock)return false;const bool z=zero_locked();const bool b=set_coast_locked(false);const bool m=mech_hw.zero_raw();return z&&b&&m;}
    void fail(Fault f){record_fault_stage(current_stage.load());gate.trip(f);policy.reset();heading_hold.reset();pitch_recovery.reset();recovery_was_owning=false;zero();}
    template<class Ports> bool group_ok(pros::MotorGroup& g,const Ports& ports){
        if(g.size()!=static_cast<int>(ports.size()))return false;
        for(std::uint8_t i=0;i<ports.size();++i){
            if(!present(ports[i],pros::c::E_DEVICE_MOTOR))return false;
            errno=0;if(g.get_port(i)!=ports[i]||errno)return false;
            errno=0;if(g.get_gearing(i)!=pros::MotorGears::blue||errno)return false;
            errno=0;if(g.get_encoder_units(i)!=pros::MotorUnits::rotations||errno)return false;
            errno=0;if(!std::isfinite(g.get_position(i))||errno)return false;
        }return true;
    }
    bool healthy(){return group_ok(left,r::drive::left_ports)&&group_ok(right,r::drive::right_ports)&&sensors_ok();}
    static void watchdog(void* ptr){auto& self=*static_cast<Runtime*>(ptr);self.watchdog_ready.store(true);
        for(;;){self.gate.monitor(pros::millis());
            if(self.gate.armed()&&(self.output_active.load()||self.mech_hw.active())&&!self.output_mode_ok()){self.record_fault_stage("watchdog mode change with active output");self.gate.trip(Fault::runtime);}
            if(self.gate.fault()!=Fault::none){self.record_fault_stage(self.current_stage.load());self.zero_ack.store(self.zero());}
            pros::delay(5);
        }
    }
    static bool setup_fault(const char* stage) {
        const int e=errno;
        std::printf("2E SETUP FAIL stage=%s errno=%d\n",stage,e);
        std::fflush(stdout);errno=e;return false;
    }
    bool setup(bool observed_calibration){
        const auto setup_started=pros::millis();
        if(!zero())return setup_fault("initial zero");
        errno=0;if(left.set_gearing_all(r::drive::cartridge)!=PROS_SUCCESS||errno)return setup_fault("left gearing");
        errno=0;if(right.set_gearing_all(r::drive::cartridge)!=PROS_SUCCESS||errno)return setup_fault("right gearing");
        errno=0;if(left.set_encoder_units_all(pros::MotorUnits::rotations)!=PROS_SUCCESS||errno)return setup_fault("left encoder units");
        errno=0;if(right.set_encoder_units_all(pros::MotorUnits::rotations)!=PROS_SUCCESS||errno)return setup_fault("right encoder units");
        brake_known=false;
        errno=0;if(left.set_brake_mode_all(pros::MotorBrake::brake)!=PROS_SUCCESS||errno)return setup_fault("left brake");
        errno=0;if(right.set_brake_mode_all(pros::MotorBrake::brake)!=PROS_SUCCESS||errno)return setup_fault("right brake");
        brake_known=true;coast_applied=false;
        errno=0;if(vertical.set_reversed(false)!=PROS_SUCCESS||errno)return setup_fault("P7 direction");
        errno=0;if(horizontal.set_reversed(false)!=PROS_SUCCESS||errno)return setup_fault("P5 direction");
        errno=0;if(!watchdog_ready.load()){
            if(!pros::c::task_create(watchdog,this,TASK_PRIORITY_DEFAULT,TASK_STACK_DEPTH_DEFAULT,"2E drive watchdog")||errno)return setup_fault("watchdog task create");
            const auto start=pros::millis();while(!watchdog_ready.load()&&pros::millis()-start<100u)pros::delay(5);
        }
        if(!watchdog_ready.load())return setup_fault("watchdog not ready");
        // Motor output remains zero during bounded IMU calibration and sensor taring.
        // Do not issue another reset if a calibration was actually observed.
        // A warm start with no observed calibration still requests a fresh reset.
        if(!observe_imu(observed_calibration))return setup_fault("IMU pre-calibration status");
        const auto start=pros::millis();
        if(!observed_calibration){
            // A reset can return EAGAIN before the calibration status is visible.
            // Accept only a successful reset or a positively observed calibration.
            // Never treat a merely ready IMU as proof of a new calibration.
            bool reset_accepted=false;
            for(unsigned attempt=1;attempt<=3 && !reset_accepted && !observed_calibration;++attempt){
                if(!observe_imu(observed_calibration))return setup_fault("IMU retry precheck");
                if(observed_calibration)break;
                errno=0;
                const auto result=pros::c::imu_reset(r::odometry::imu_port);
                const int reset_error=errno;
                if(result==PROS_SUCCESS && reset_error==0){reset_accepted=true;break;}
                if(reset_error!=EAGAIN){errno=reset_error;return setup_fault("IMU reset");}
                std::printf("6D2 IMU RETRY attempt=%u errno=%d; observing status\n",attempt,reset_error);std::fflush(stdout);
                const auto retry_start=pros::millis();
                while(pros::millis()-retry_start<400u && !observed_calibration){
                    if(!observe_imu(observed_calibration))return setup_fault("IMU retry status");
                    if(!observed_calibration)pros::delay(25);
                }
            }
            if(!reset_accepted&&!observed_calibration){errno=EAGAIN;return setup_fault("IMU reset retries exhausted");}
        }
        // Give a confirmed calibration its own bounded readiness window.
        const auto ready_start=pros::millis();
        std::printf("3D CALIBRATING path=%s ms=%lu; keep robot stationary\n",observed_calibration?"observed_existing":"fresh_reset",static_cast<unsigned long>(pros::millis()));std::fflush(stdout);
        unsigned stable=0;
        while(pros::millis()-ready_start<6000u&&stable<5){stable=imu_ok()?stable+1:0;pros::delay(50);}
        if(stable<5){
            const int e=errno;errno=0;const auto st=pros::c::imu_get_status(r::odometry::imu_port);const int se=errno;
            errno=0;const double heading=pros::c::imu_get_rotation(r::odometry::imu_port);const int he=errno;
            std::printf("2E IMU TIMEOUT raw=%u status_errno=%d rotation=%.4f rotation_errno=%d stable=%u\n",static_cast<unsigned>(st),se,heading,he,stable);
            errno=e;return setup_fault("IMU stable timeout");
        }
        std::printf("3D IMU READY ms=%lu wait_ms=%lu\n",static_cast<unsigned long>(pros::millis()),static_cast<unsigned long>(pros::millis()-start));
        errno=0;if(pros::c::imu_tare_rotation(r::odometry::imu_port)!=PROS_SUCCESS||errno)return setup_fault("IMU tare");
        errno=0;if(vertical.reset_position()!=PROS_SUCCESS||errno)return setup_fault("P7 zero");
        errno=0;if(horizontal.reset_position()!=PROS_SUCCESS||errno)return setup_fault("P5 zero");
        errno=0;if(left.tare_position_all()!=PROS_SUCCESS||errno)return setup_fault("left motor tare");
        errno=0;if(right.tare_position_all()!=PROS_SUCCESS||errno)return setup_fault("right motor tare");
        pros::delay(100);
        // Preserve the original EZ driver startup inhibit (1500 ms from program boot).
        while(pros::millis()<1500u)pros::delay(10);
        double yaw=0;
        const auto near_zero=[](float x){return std::isfinite(x)&&std::abs(x)<=0.10F;};
        if(!healthy()){
            const int e=errno;
            const bool l=group_ok(left,r::drive::left_ports),rr=group_ok(right,r::drive::right_ports);
            const bool p7=tracker_ok(r::odometry::vertical_port),p5=tracker_ok(r::odometry::horizontal_port),im=imu_ok();
            std::printf("2E HEALTH RECHECK left=%d right=%d P7=%d P5=%d IMU=%d\n",l,rr,p7,p5,im);
            errno=e;return setup_fault("post-tare health");
        }
        if(!imu_ok(&yaw))return setup_fault("post-tare IMU read");
        if(std::abs(yaw)>1.0){std::printf("2E ZERO CHECK IMU=%.4f limit=1deg\n",yaw);return setup_fault("IMU not zero");}
        const float vd=v.getDistanceTraveled();
        if(!near_zero(vd)){std::printf("2E ZERO CHECK P7=%.4f limit=0.10in\n",vd);return setup_fault("P7 not zero");}
        const float hd=h.getDistanceTraveled();
        if(!near_zero(hd)){std::printf("2E ZERO CHECK P5=%.4f limit=0.10in\n",hd);return setup_fault("P5 not zero");}
        const float fd=fallback.getDistanceTraveled();
        if(!near_zero(fd)){std::printf("2E ZERO CHECK right=%.4f limit=0.10in\n",fd);return setup_fault("right encoder not zero");}
        // Same native sensor layout and update() algorithm as Chassis::calibrate;
        // run the odometry update only in this task (no background init()).
        if constexpr(phase6c::native||phase6c::shadow||phase6c::powered){
            const auto settings=[](phase6c::Gains g){return lemlib::ControllerSettings(g.p,g.i,g.d,g.windup,g.small,g.small_ms,g.large,g.large_ms,g.slew);};
            drive.horizontalDrift=phase6c::drift;
            native_chassis.emplace(drive,settings(phase6c::lateral),settings(phase6c::angular),lemlib::OdomSensors{&v,&fallback,&h,nullptr,&imu});
        }
        lemlib::setSensors({&v,&fallback,&h,nullptr,&imu},drive);
        lemlib::update();lemlib::setPose(lemlib::Pose(0,0,0));
        if(!gate.arm(pros::millis()))return setup_fault("gate arm");
        if(!initialize_mechanisms_at_startup())return setup_fault("mechanism startup home/configuration");
        gate.heartbeat(pros::millis());
        initialized=true;
        std::printf("2E CONFIG track=%.3f P7offset=%.3f P5offset=%.3f wheelRPM=%.1f blue=1 units=rotations\n",*r::drive::track_width_in,*r::odometry::vertical_offset_in,*r::odometry::horizontal_offset_in,r::drive::wheel_rpm);
        errno=0;const auto status=pros::c::imu_get_status(r::odometry::imu_port);
        std::printf("2E IMU raw=%u ready=%d\n",static_cast<unsigned>(status),static_cast<int>(!errno&&imu_status_ready(static_cast<unsigned>(status))));
        std::printf("6A READY: normal driver; no lift caps; live recovery=%d; bounded heading hold, EZ manual turn, 12000mV, turn=1.30, active brake kP=3.0; UP=coast, A=stop all; AUTON GUARDED; mechanisms homed automatically; DOWN=intake 38.5deg; ms=%lu setup_ms=%lu\n",static_cast<int>(LiveRecovery::active_enabled),static_cast<unsigned long>(pros::millis()),static_cast<unsigned long>(pros::millis()-setup_started));std::fflush(stdout);
        return true;
    }
    // Diagnostic snapshots preserve the existing fail-closed input checks.
    struct InputTrace {
        int connected=-999, a=-999, y=-999, x=-999, up=-999, error=0;
        const char* stage="mode";
    } trace;
    DriveInput input(){
        trace=InputTrace{};
        DriveInput a{};a.allowed=mode_ok();if(!a.allowed)return a;
        trace.stage="connection";
        errno=0;trace.connected=controller.is_connected();trace.error=errno;
        // PROS 4.2.1 returns raw VEX connection status; accept observed 1 or 2 only.
        if((trace.connected!=1&&trace.connected!=2)||trace.error)return a;
        trace.stage="A";
        errno=0;trace.a=controller.get_digital(pros::E_CONTROLLER_DIGITAL_A);trace.error=errno;
        if(trace.error||(trace.a!=0&&trace.a!=1))return a;
        trace.stage="leftY";
        errno=0;trace.y=controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);trace.error=errno;
        if(trace.error||trace.y< -127||trace.y>127)return a;
        trace.stage="rightX";
        errno=0;trace.x=controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);trace.error=errno;
        if(trace.error||trace.x< -127||trace.x>127)return a;
        trace.stage="UP";
        errno=0;trace.up=controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP);trace.error=errno;
        if(trace.error||(trace.up!=0&&trace.up!=1))return a;
        trace.stage="ok";
        return {true,true,trace.a==1,trace.y,trace.x};
    }
    Buttons read_buttons(){
        Buttons b{};
        auto read=[&](pros::controller_digital_e_t button,bool& dest){errno=0;const int v=controller.get_digital(button);if(errno||(v!=0&&v!=1))return false;dest=v==1;return true;};
        b.valid=read(pros::E_CONTROLLER_DIGITAL_L1,b.l1)&&read(pros::E_CONTROLLER_DIGITAL_L2,b.l2)&&read(pros::E_CONTROLLER_DIGITAL_DOWN,b.down)&&read(pros::E_CONTROLLER_DIGITAL_R1,b.r1)&&read(pros::E_CONTROLLER_DIGITAL_B,b.b)&&read(pros::E_CONTROLLER_DIGITAL_X,b.x);
        return b;
    }
    // The team must physically place the lift at bottom before program start.
    // Run once during setup, not on driver entry, reconnect or a button press.
    bool initialize_mechanisms_at_startup(){
        if(mech_initialized)return false;
        OutputLock lock(gate);if(!lock||!gate.permitted())return false;
        if(!mech_hw.startup_initialize(mechanisms,pros::millis()))return false;
        mech_initialized=true;
        std::printf("4D MECH HOME: P16=%.2f; claw commanded closed; limits 2..3000deg\n",mechanisms.status().lift.position);
        return true;
    }
    bool mechanism_tick(const Buttons& b,bool allow,std::uint32_t now){
        OutputLock lock(gate);if(!lock)return false;
        if(!allow||!b.valid||!gate.permitted()||!mode_ok()){
            prev_r1=prev_down=false;
            if(mech_session){mech_session=false;return mechanisms.stop();}
            return mech_hw.zero_raw();
        }
        const bool r1_edge=b.r1&&!prev_r1,down_edge=b.down&&!prev_down;
        prev_r1=b.r1;prev_down=b.down;
        if(!mech_initialized)return false;
        if(!mech_session){
            if(!b.neutral())return true;
            if(!mechanisms.begin(mech::Mode::driver,now))return false;
            mech_session=true;return true;
        }
        return mechanisms.driver_tick({b.l1,b.l2,down_edge,r1_edge,b.b,b.x},now);
    }
    legacy::Feedback feedback(){
        legacy::Feedback f{};f.sampled_ms=pros::millis();
        // group_ok() already verified every signed port, gear and encoder unit.
        // Read only signed first motor of each group, as the original EZ code did.
        errno=0;const double l=left.get_position(0);const int le=errno;
        errno=0;const double rr=right.get_position(0);const int re=errno;
        f.left={l,legacy::Units::rotations,true};f.right={rr,legacy::Units::rotations,true};
        f.valid=!le&&!re&&std::isfinite(l)&&std::isfinite(rr);
        return f;
    }
    bool permitted_now(){return gate.permitted()&&mode_ok();}
    bool write(DriveOutput out){
        OutputLock lock(gate);if(!lock)return false;
        if(!out.active||!permitted_now()){
            const bool z=zero_locked();const bool b=set_coast_locked(false);
            return !out.active&&z&&b;
        }
        if(!set_coast_locked(policy.coast())){zero_locked();return false;}
        if(!out.left&&!out.right)return zero_locked();
        if(!permitted_now()){zero_locked();return false;}
        output_active.store(true);
        const bool l=diagnostic_write(0,out.left);
        if(!l||!permitted_now()){zero_locked();return false;}
        const bool rr=diagnostic_write(1,out.right);
        if(!rr||!permitted_now()){zero_locked();return false;}
        return true;
    }
    // Single synchronous command; one attempt per boot. No callback owns output.
    void native_tick(diagnostics::Frame& diagnostic,lemlib::Pose p){
        if(!zero()){fail(Fault::write);return;}
        if constexpr(phase6c::powered){
            if(native_attempted||!auton_request.authorized(enabled_auton())){gate.heartbeat(pros::millis());return;}
        }else if constexpr(phase6c::shadow){
            if(shadow_input(false))shadow_armed=true;
            if(native_attempted||!shadow_armed||!shadow_input(true)){
                gate.heartbeat(pros::millis());return;
            }
        }else{
            if(pros::competition::is_disabled())native_seen_disabled=true;
            if(native_attempted||!native_seen_disabled||!native_mode_ok()){
                gate.heartbeat(pros::millis());return;
            }
        }
        native_attempted=true;native_fault_baseline.reset();native_reason=0;native_block_port=native_block_errno=0;native_block_faults=0;
        const auto c=phase6c::powered?autons::qualification_command():phase6c::preset(phase6c::test);
        if((phase6c::powered&&!native_mode_ok())||!native_chassis||!n::valid(c)||(!phase6c::shadow&&!native_motor_health())||!phase6e1::start_pose_ok(p.x,p.y,p.theta)){
            native_state=3;if(!native_reason)native_reason=5;native_metrics.sample(p.x,p.y,p.theta,pros::millis());fill_native_diagnostics(diagnostic);gate.heartbeat(pros::millis());return;
        }
        native_owner=pros::c::task_get_current();
        if(!native_owner){native_state=3;fail(Fault::worker);return;}
        current_stage.store("6C native commissioning");
        native_start=pros::millis();native_last_sample=native_start-10u;
        native_metrics.reset(native_start);native_lateral_trace=PidTrace{};native_angular_trace=PidTrace{};
        shadow_denial=nullptr;shadow_denial_value=shadow_denial_errno=0;shadow_denial_ms=shadow_denial_gate=0;
        native_state=1;native_active.store(true);native_cancel.store(false);
        gate.deadline(native_start,static_cast<unsigned>(c.timeout_ms)+50u);
        gate.heartbeat(native_start);
        native_guard.emplace(c,native_cancel,native_env,native_start);
        auto& g=*native_guard;
        const bool bound=n::bind_native_output(g);
        if(bound){
            // Only the three patched, synchronous methods. No stock swing,
            // arcade, native async, native task or cross-task odometry calls.
            if constexpr(phase6c::powered)autons::run_qualification(*native_chassis,c);
            else switch(c.kind){
            case n::Kind::point:native_chassis->moveToPoint(c.x,c.y,c.timeout_ms,n::point_params(c),false);break;
            case n::Kind::turn:native_chassis->turnToHeading(c.heading,c.timeout_ms,n::turn_params(c),false);break;
            case n::Kind::pose:native_chassis->moveToPose(c.x,c.y,c.heading,c.timeout_ms,n::pose_params(c),false);break;
            default:g.reject(n::OutputFault::unsupported);break;
            }
        }
        const bool clean=bound&&g.complete_clean(); // must be finished by archive before return
        const bool finished=bound&&g.finish();
        const bool unbound=bound&&n::unbind_native_output(g);
        native_fault=static_cast<unsigned>(g.fault());
        const bool stopped=zero();
        native_elapsed=pros::millis()-native_start;
        gate.clear_deadline();
        if(clean&&finished&&unbound&&stopped&&gate.permitted())native_state=2;
        else {native_state=4;fail(Fault::worker);}
        native_active.store(false);
        if constexpr(phase6c::shadow){
            // Only after zero, unbind and disarm; first cause is preserved.
            std::printf("6D1 RESULT state=%u nf=%u dt=%u stop=%d unbound=%d first=%s value=%d errno=%d at=%u gate_before=%u\n",
                native_state,native_fault,native_elapsed,static_cast<int>(stopped),static_cast<int>(unbound),
                shadow_denial?shadow_denial:"none",shadow_denial_value,shadow_denial_errno,shadow_denial_ms,shadow_denial_gate);
            std::fflush(stdout);
        }
        // Fresh pose after actual synchronous return; still same sole odom owner.
        if(sensors_ok()){
            lemlib::update();const auto end=lemlib::getPose();
            if(n::finite({end.x,end.y,end.theta})){diagnostic.x=end.x;diagnostic.y=end.y;diagnostic.heading=end.theta;diagnostic.valid|=1;native_metrics.sample(end.x,end.y,end.theta,pros::millis());}
        }
        if constexpr(phase6c::powered){
            // Hand back only after synchronous return, zero and unbind. A fault
            // remains latched; a clean return requires a new neutral driver rebase.
            policy.reset();heading_hold.reset();pitch_recovery.reset();recovery_was_owning=false;
            fill_native_diagnostics(diagnostic);
        }
        diagnostic.ms=pros::millis();diagnostic.request_l=diagnostic.request_r=0;
        if(gate.permitted())gate.heartbeat(pros::millis());
    }
    void tick(){
        struct Publication {
            Runtime& rt;unsigned started=pros::micros();diagnostics::Frame f{};
            ~Publication(){const int saved=errno;f.fault=static_cast<unsigned>(rt.gate.fault());
                const auto fault_stage=rt.first_fault_stage.load();f.stage=fault_stage?fault_stage:rt.current_stage.load();
                const auto st=rt.mechanisms.status();
                f.mech_initialized=rt.mech_initialized;f.mech_session=rt.mech_session;
                f.p16_deg=st.lift.position;f.lift_mode=static_cast<int>(st.lift.mode);f.lift_result=static_cast<int>(st.lift.result);
                f.claw_known=st.claw_known;f.claw_open=st.claw_open;f.mech_fault=st.fault;f.preset_accepted=st.preset_accepted;
                f.zero_ack=rt.zero_ack.load();f.native_state=rt.native_state;f.native_fault=rt.native_fault;f.native_elapsed=rt.native_elapsed;rt.fill_native_diagnostics(f);
                f.loop_us=pros::micros()-started;diagnostics::publish(f);errno=saved;}
        } publication{*this};
        auto& diagnostic=publication.f;
        const auto now=pros::millis();tick_gap_ms=last_tick_ms?now-last_tick_ms:0;last_tick_ms=now;diagnostic.ms=now;diagnostic.period_ms=tick_gap_ms;
        if(!initialized||!gate.permitted()){policy.reset();heading_hold.reset();pitch_recovery.reset();recovery_was_owning=false;zero();return;}
        current_stage.store("drive motor health");
        if(!group_ok(left,r::drive::left_ports)||!group_ok(right,r::drive::right_ports)){fail(Fault::runtime);return;}
        current_stage.store("P5/P7/P20 health");
        if(!sensors_ok()){fail(Fault::runtime);return;}
        current_stage.store("odometry update");
        lemlib::update();const auto p=lemlib::getPose();
        if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.theta)){fail(Fault::runtime);return;}
        diagnostic.x=p.x;diagnostic.y=p.y;diagnostic.heading=p.theta;diagnostic.valid|=1;
        if constexpr(phase6c::native||phase6c::shadow){native_tick(diagnostic,p);return;}
        if constexpr(phase6c::powered){
            if(!mode_ok()){
                // Disabled or autonomous: no normal driver/mechanism output.
                policy.reset();heading_hold.reset();pitch_recovery.reset();recovery_was_owning=false;
                if(!mechanism_tick(Buttons{},false,pros::millis())){fail(Fault::runtime);return;}
                if(!zero()){fail(Fault::write);return;}
                if(auton_request.authorized(enabled_auton()))native_tick(diagnostic,p);
                if(gate.permitted())gate.heartbeat(pros::millis());
                return;
            }
        }
        current_stage.store("controller input");
        auto in=input();
        const auto buttons=in.valid?read_buttons():Buttons{};
        if(in.valid&&!buttons.valid){in.valid=false;trace.stage="mechanism buttons";trace.error=errno;}
        errno=0;const int y=in.valid?controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y):0;
        if(errno||(y!=0&&y!=1)){in.valid=false;trace.stage="Y";trace.error=errno;}
        if constexpr(phase6c::bench){
            // Bench-only build: no joystick motion or mechanism controls. Existing
            // output owner, lock, watchdog, zero and health paths remain in use.
            current_stage.store("6C bench eligibility");
            errno=0;const int r2=in.valid?controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2):0;
            const bool r2_valid=errno==0&&(r2==0||r2==1);
            bool safe=in.valid&&in.allowed&&!in.held&&buttons.valid&&buttons.neutral()&&y==0&&
                std::abs(in.forward)<=5&&std::abs(in.turn)<=5&&r2_valid&&gate.permitted();
            // This limited diagnostic permits the pre-existing exact bit 0x02
            // only; other faults, read failures, heat or excess current abort.
            if(safe){
                for(int port:{6,4,3,2}){
                    errno=0;const auto faults=pros::c::motor_get_faults(port);if(errno||(faults!=0&&faults!=2)){safe=false;break;}
                    errno=0;const auto temp=pros::c::motor_get_temperature(port);if(errno||!std::isfinite(temp)||temp>=50||temp<0){safe=false;break;}
                    errno=0;const auto amps=pros::c::motor_get_current_draw(port);if(errno||amps<0||amps>1500){safe=false;break;}
                }
            }
            // No mechanism session can be opened in this build. Stop before drive.
            if(!mechanism_tick(Buttons{},false,now)){fail(Fault::runtime);return;}
            errno=0;const double lift_pos=raw_mech.lift_position();
            safe=safe&&!errno&&std::isfinite(lift_pos)&&std::abs(lift_pos)<=3.0;
            const int mv=bench_pulse.step(safe,r2==1,now);
            diagnostic.valid|=4;diagnostic.request_l=mv;diagnostic.request_r=mv;
            diagnostic.active=mv!=0;diagnostic.bench_safe=safe;diagnostic.bench_held=r2==1;
            current_stage.store("6C bench output");
            // Use existing owner and mode check. No bypass of interlock. Explicit
            // zero on release/abort; inactive outputs select normal brake mode.
            if(!write({mv,mv,mv!=0})){fail(Fault::write);return;}
            if(!gate.permitted()){fail(Fault::runtime);return;}
            gate.heartbeat(pros::millis());return;
        }
        current_stage.store("drive feedback and policy");
        diagnostic.raw_y=trace.y;diagnostic.raw_x=trace.x;
        diagnostic.controller=trace.connected;diagnostic.stop_a=trace.a;diagnostic.input_stage=trace.stage;diagnostic.input_error=trace.error;
        diagnostic.y_button=in.valid?y:-999;diagnostic.buttons_valid=buttons.valid;
        diagnostic.l1=buttons.l1;diagnostic.l2=buttons.l2;diagnostic.down=buttons.down;
        diagnostic.r1=buttons.r1;diagnostic.b=buttons.b;diagnostic.x_button=buttons.x;
        if(in.valid){
            diagnostic.valid|=2;
            diagnostic.forward=std::abs(in.forward)<=5?0:in.forward;
            diagnostic.turn=std::abs(in.turn)<=5?0:static_cast<int>(std::clamp(1.30*in.turn,-127.0,127.0));
            if(const auto mixed=legacy::arcade_mix(in.forward,in.turn)){diagnostic.mix_l=mixed->left;diagnostic.mix_r=mixed->right;}
        }
        const auto fb=feedback();
        const auto result=policy.step(in,trace.up==1,fb,pros::millis());
        if(!result){fail(Fault::runtime);return;}
        diagnostic.baseline_l=result->left;diagnostic.baseline_r=result->right;
        auto out=heading_hold.apply(in,*result,p.theta,now);
        diagnostic.hh_l=out.left;diagnostic.hh_r=out.right;
        diagnostic.hh_engaged=heading_hold.engaged();diagnostic.target=heading_hold.target();
        diagnostic.error=heading_hold.error();diagnostic.rate=heading_hold.rate();diagnostic.correction=heading_hold.correction();
        const auto requested=out;
        current_stage.store("anti-tip read-only sample");
        const auto sample_now=pros::millis();
        if(anti_tip.due(sample_now)) {
            const int saved_errno=errno;
            errno=0;
            const auto angles=pros::c::imu_get_euler(r::odometry::imu_port);
            const bool ok=errno==0;
            anti_tip.update(pros::millis(),ok,angles.pitch,angles.roll);
            errno=saved_errno;
        }
        const auto recovery_now=pros::millis();
        const auto recovery=pitch_recovery.apply(in,requested,y==1,buttons.valid&&buttons.neutral(),anti_tip.snapshot(recovery_now),recovery_now);
        if(recovery.owns||recovery_was_owning){
            out=recovery.output;
            heading_hold.reset();
            // Do not let neutral active braking pull back toward the pre-recovery pose.
            if(in.valid&&in.allowed&&!in.held&&out.active){
                if(!policy.rebase(fb,recovery_now)){fail(Fault::runtime);return;}
                if(!recovery.owns&&std::abs(in.forward)<=5&&std::abs(in.turn)<=5)out={0,0,true};
            }
        }
        recovery_was_owning=recovery.owns;
        diagnostic.valid|=4;diagnostic.request_l=out.left;diagnostic.request_r=out.right;
        diagnostic.active=out.active;diagnostic.coast=policy.coast();
        diagnostic.recovery_state=static_cast<int>(recovery.state);diagnostic.recovery_owns=recovery.owns;
        diagnostic.recovery_proposed=recovery.proposed_mv;diagnostic.recovery_arm=static_cast<int>(pitch_recovery.arm());
        const auto tilt=anti_tip.snapshot(pros::millis());
        diagnostic.at_valid=tilt.valid;diagnostic.at_rate_valid=tilt.rate_valid;
        diagnostic.pitch=tilt.pitch;diagnostic.roll=tilt.roll;diagnostic.pitch_rate=tilt.pitch_rate;diagnostic.roll_rate=tilt.roll_rate;
        current_stage.store("drive output");
        if(!write(out)){fail(Fault::write);return;}
        current_stage.store("mechanism tick");
        if(!mechanism_tick(buttons,in.valid&&in.allowed&&!in.held&&out.active,pros::millis())){fail(Fault::runtime);return;}
        current_stage.store("post-output interlock");
        if(!gate.permitted()){fail(Fault::runtime);return;}
        gate.heartbeat(pros::millis());
        current_stage.store("telemetry/loop delay");
        // Publication destructor copies data only. Background observer owns all driver diagnostics.
    }
};
void service(void*){
    std::printf("6C COMMISSIONING BOOT: stationary from power-on; lift at verified bottom; guarded test only\n");std::fflush(stdout);
    bool observed_calibration=false;
    if(!discover_devices(observed_calibration)){std::printf("2E FAULT: device discovery; no drive constructed\n");return;}
    std::printf("3D DISCOVERY READY ms=%lu observed_calibration=%d\n",static_cast<unsigned long>(pros::millis()),static_cast<int>(observed_calibration));std::fflush(stdout);
    static Runtime rt;
    if(!rt.setup(observed_calibration)){rt.fail(Fault::runtime);std::printf("2E FAULT: setup; restart required\n");std::fflush(stdout);for(;;){rt.zero();pros::delay(20);}}
    std::printf("6E1 MODE bench=%d powered=%d shadow=%d test=%d; powered trigger=autonomous\n",static_cast<int>(phase6c::bench),static_cast<int>(phase6c::powered),static_cast<int>(phase6c::shadow),phase6c::test);
    std::fflush(stdout);
    diagnostics::start();
    if constexpr(phase6c::powered){
        auton_request.ready();
        std::printf("6E1 AUTON READY: enable autonomous after this line; A or disable stops; no R2\n");
        std::fflush(stdout);
    }
    for(;;){rt.tick();pros::delay(10);}
}
}
void start_runtime(){
    static pros::Task owner(service,nullptr,"2E commissioning");(void)owner;
    // PROS runs initialize before the competition callback. Do not return
    // early in the powered build: Timed Run can dispatch autonomous at once.
    // No request is queued, and a setup failure remains fail-closed.
    if constexpr(phase6c::powered){
        const auto started=pros::millis();
        while(!auton_request.is_ready()&&pros::millis()-started<8000u)pros::delay(20);
        std::printf("6E1 INIT RETURN ready=%d t=%lu\n",static_cast<int>(auton_request.is_ready()),static_cast<unsigned long>(pros::millis()));
        std::fflush(stdout);
    }
}
bool request_autonomous(){
    if constexpr(phase6c::powered)return auton_request.request(enabled_auton());
    return false;
}
void revoke_autonomous(){auton_request.revoke();}
}
