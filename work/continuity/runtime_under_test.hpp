// Generated from actual current robot_runtime.cpp, no copied policy implementation.
void lock_timeout(const char* mutex){
 const auto id=std::strcmp(mutex,"output_mutex")==0?robot::continuity::Code::lock_output:std::strcmp(mutex,"mechanism_mutex")==0?robot::continuity::Code::lock_mechanism:robot::continuity::Code::lock_transition;
 robot::continuity::ledger.note(id,pros::millis(),robot::continuity::Effect::global);
 owner=Owner::none;faulted=true;stop_pending=true;reason="control lock timeout";
}
bool native_health(bool capture=false,bool open_trace=false,bool driver_only=false){
    const bool overlap=overlap_diagnostic.load();
    if(overlap&&!strict_session_mode_ok()){reason="overlap field connected";return false;}
    open_trace=!overlap&&(open_trace||pinnacle_active.load());
    if(!driver_only&&!autonomous_mechanisms_qualified&&!pinnacle_active.load()){
        const double lift=mechanism_hw.lift_position();

        if(!std::isfinite(lift)||std::abs(lift)>3.0){
            reason="lift not at home";
            return false;
        }
    }

    for(int port:{6,4,3,2}){
        errno=0;
        const auto bits=pros::c::motor_get_faults(port);
        robot::motor_health::danger(port,bits,!errno&&bits!=unsigned(PROS_ERR));

        if(errno||bits==unsigned(PROS_ERR)){
            reason="motor communication";robot::continuity::ledger.note(robot::continuity::Code::drive_read,pros::millis(),robot::continuity::Effect::global,port);
            return false;
        }

        // Native firmware protection remains enabled. Warm-drive continuity
        // is allowed only with valid temperature feedback and no hard electrical fault.
        errno=0;
        const double t=pros::c::motor_get_temperature(port);
        if(errno||!std::isfinite(t)||t<0){
            telemetry::printf("DRIVE TEMPERATURE INVALID port=%d value=%.2f faults=%lu\n",port,t,(unsigned long)bits);
            reason="motor temperature read";robot::continuity::ledger.note(robot::continuity::Code::drive_read,pros::millis(),robot::continuity::Effect::global,port);
            return false;
        }
        constexpr double warm_c=50.0, stop_c=65.0;
        const bool warm=t>=warm_c;
        const bool thermal_flag=(bits&1u)!=0u;
        // Never treat H-bridge overcurrent, unknown flags or inconsistent
        // thermal reports as ordinary warmth.
        if((bits&2u)!=0u||(bits&~7u)!=0u||(thermal_flag&&!warm)){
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
        if(capture||baseline_faults[port]!=bits||drive_warm[port]!=warm){
            telemetry::printf("DRIVE THERMAL port=%d temp_c=%.2f faults=%lu policy=%s\n",
                        port,t,(unsigned long)bits,warm?"warm; native protection retained":"normal");
        }
        baseline_faults[port]=bits;
        drive_warm[port]=warm;

        errno=0;
        const auto ma=pros::c::motor_get_current_draw(port);

        if(errno||ma<0){
            if(open_trace){if(capture)telemetry::printf("DRIVE CURRENT INVALID port=%d; telemetry only\n",port);continue;}
            reason="motor current read";robot::continuity::ledger.note(robot::continuity::Code::drive_read,pros::millis(),robot::continuity::Effect::global,port);return false;
        }
        // Ordinary healthy-drive tests share the Pinnacle warning threshold,
        // but still require valid current telemetry and a verified native limit.
        // Keep the old conservative cutoff for low-power and electrical-fault tests.
        const bool normal_monitor=!open_trace&&(driver_only||!low_power.load());
        if(!open_trace){
            const bool conservative=!driver_only&&(low_power.load()||(bits&~4u)!=0u);
            if(ma>(conservative?2000:2500)){
                telemetry::printf(
                    "DRIVE CURRENT STOP port=%d ma=%ld cutoff=%d faults=%lu temp_c=%.2f\n",
                    port,(long)ma,conservative?2000:2500,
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
            if(!capture&&high&&(!drive_current_warning[port]||now-last_drive_current_log[port]>=250u)){
                telemetry::printf("DRIVE CURRENT WARNING port=%d ma=%ld; native limit retained\n",port,(long)ma);
                last_drive_current_log[port]=now;
            }
            drive_current_warning[port]=high;
        }
    }

    return true;
}
bool driver_health_ready(bool recovery=false){
    const unsigned passes=recovery?3u:1u;
    for(unsigned pass=0;pass<passes;++pass){
        if(!driver_mode()||!native_health(false,false,true))return false;
        if(pass+1<passes)pros::delay(10);
    }
    return true;
}
bool raw_zero(){
    const bool l=checked_write([]{return hw::left.pros::MotorGroup::move_voltage(0);});
    const bool r=checked_write([]{return hw::right.pros::MotorGroup::move_voltage(0);});
    robot::motor_health::command(6,0,1,pros::millis(),l);robot::motor_health::command(4,0,1,pros::millis(),l);robot::motor_health::command(3,0,1,pros::millis(),r);robot::motor_health::command(2,0,1,pros::millis(),r);
    left_command=right_command=0;
    const bool lb=checked_write([]{return hw::left.pros::MotorGroup::set_brake_mode_all(pros::MotorBrake::brake);});
    const bool rb=checked_write([]{return hw::right.pros::MotorGroup::set_brake_mode_all(pros::MotorBrake::brake);});
    const bool stopped=l&&r&&lb&&rb;
    if(!stopped){owner=Owner::none;faulted=true;stop_pending=true;robot::continuity::ledger.note(robot::continuity::Code::zero_unconfirmed,pros::millis(),robot::continuity::Effect::global);}
    return stopped;
}
void revoke(const char* why,bool latch){
    driver_read_hold=false; // a driver-only pause never crosses an ownership/mode transition
    owner=Owner::none; // revoke authority before any potentially contended stop acquisition
    const auto id=std::strcmp(why,"driver heartbeat")==0?robot::continuity::Code::heartbeat:std::strcmp(why,"disabled")==0||std::strcmp(why,"competition mode")==0?robot::continuity::Code::mode:robot::continuity::Code::safety;
    robot::continuity::ledger.note(id,pros::millis(),latch?robot::continuity::Effect::global:robot::continuity::Effect::milestone);
    {Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return;}owner=Owner::none;pinnacle_active=false;overlap_diagnostic=false;pinnacle_field_session=false;active_pinnacle_deadline_ms=pinnacle_deadline_ms;const bool stopped=raw_zero();reason=why;if(latch||!stopped)faulted=true;if(!stopped)telemetry::printf("STOP WARNING: drivetrain zero/brake acknowledgement failed; outputs revoked\n");}
    robot::stop_mechanisms();
}
void service_pending_stop(){
    if(!stop_pending.load())return;
    bool drive=false,mechanisms=false;
    if(output_mutex.take(0)){drive=raw_zero();output_mutex.give();}
    if(mechanism_mutex.take(0)){
        robot::toggle_auto::cancel();driver_mechanism_session=false;auton_mechanism_session=false;
        mechanism_controller.stop();const bool lift=mechanism_hw.write_lift({});const bool toggle=mechanism_hw.write_toggle(0);
        mechanisms=lift&&toggle;record_toggle_command(toggle?0:999);mechanism_mutex.give();
    }
    // Retain the latch/reason: acknowledgement is not permission to resume.
    if(drive&&mechanisms)stop_pending=false;
}
namespace robot {
void stop_mechanisms(){
    Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return;}
    toggle_auto::cancel();
    mechanism_controller.stop();
    const bool lift_zero=mechanism_hw.write_lift({});const bool toggle_zero=mechanism_hw.write_toggle(0);
    if(!lift_zero||!toggle_zero){owner=Owner::none;faulted=true;stop_pending=true;robot::continuity::ledger.note(robot::continuity::Code::zero_unconfirmed,pros::millis(),robot::continuity::Effect::global);}
    record_toggle_command(toggle_zero?0:999);
    driver_mechanism_session=false;
    auton_mechanism_session=false;
}
void disable_robot(){Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return;}if(!ready)return;revoke("disabled",false);if(odom_started.load())chassis.cancelAllMotions();}
bool begin_driver(){
    const char* pending_health=driver_health_recovery_pending()?reason.load():nullptr;
    Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
    if(!ready||!driver_mode()){telemetry::printf("DRIVER BLOCK startup/mode: %s\n",reason.load());return false;}
    const bool previous_latch=faulted.load();
    revoke("transition",false);drain_native();
    if(stop_pending.load()){reason="driver entry stop pending";return false;}
    // An autonomous latch is not itself a reason to deny driver control.
    // Confirm the previous owner has stopped its mechanism outputs before rearming.
    {Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        const bool lift_zero=mechanism_hw.write_lift({});
        const bool toggle_zero=mechanism_hw.write_toggle(0);
        if(!lift_zero||!toggle_zero){reason="driver entry mechanism zero unconfirmed";return false;}
    }
    if(!driver_health_ready(pending_health!=nullptr)){faulted=true;return false;} // health failure is visible; no powered owner is granted
    Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return false;}
    // Fresh driver-mode entry after draining native motion and confirming zero/brake.
    if(!driver_mode()||!raw_zero()){
        raw_zero();faulted=true;reason="driver entry zero/brake/mode";return false;
    }
    if(pending_health&&!health_recovery_neutral()){faulted=true;reason=pending_health;return false;}
    if(previous_latch)telemetry::printf("DRIVER WARNING: previous runtime latch; fresh driver entry after verified zero/brake writes; neutral rearm required\n");
    driver_read_hold=false;driver_read_budget={};faulted=false;driver_beat=pros::millis();owner=Owner::driver;reason="driver";continuity::ledger.resolve_global(pros::millis());return true;
}
bool begin_autonomous(bool low){
    if(pinnacle::config::calibration_only)return false;
    Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
    if(!ready||faulted)return false;
    if(!mechanisms_ready.load()){reason="mechanism home unavailable";return false;}
    revoke("transition",false);drain_native();low_power=low;
    {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}if(faulted||!raw_zero()){reason="autonomous entry zero unconfirmed";return false;}}
    if(!auton_mode()){reason="not autonomous";return false;}
    if(!emergency_clear()){reason="A/disconnected";return false;}
    if(!sensors_healthy()){reason="sensor health";return false;}
    if(!native_health(true))return false;
    {Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}const bool l=mechanism_hw.write_lift({});const bool t=mechanism_hw.write_toggle(0);if(!l||!t){reason="autonomous entry mechanism zero unconfirmed";return false;}}
    {Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return false;}low_power_started=pros::millis();owner=Owner::autonomous;reason="running";}
    if(low)telemetry::printf("SUPERVISED LOW POWER: faults 2 on P2/P3 retained; cap=30; no full-power clearance\n");
    {Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return false;}auton_mechanism_session=autonomous_mechanisms_qualified&&mechanism_controller.begin(mechanisms::Mode::autonomous,pros::millis());}
    return true;
}
bool driver_health_recovery_pending(){
    if(!driver_mode()||!faulted.load())return false;
    const char* why=reason.load();
    return std::strcmp(why,"motor protective fault")==0||std::strcmp(why,"motor communication")==0||
        std::strcmp(why,"motor temperature read")==0||std::strcmp(why,"motor current read")==0||
        std::strcmp(why,"motor temperature")==0||std::strcmp(why,"motor current")==0;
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
bool driver_isolated_toggle(mechanisms::DriverInput in,bool allowed){
    Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
    toggle_auto::cancel(); // never restart automatic color control in a quarantined session
    const bool lift_zero=mechanism_hw.write_lift({});
    if(!lift_zero){owner=Owner::none;faulted=true;stop_pending=true;return false;}
    const bool authorized=allowed&&isolated_toggle_authorized&&!isolated_toggle_failed&&!motor_health::active(19)&&owner==Owner::driver&&!faulted&&!driver_read_hold.load()&&driver_mode()&&emergency_clear();
    const int command=authorized&&(in.b!=in.x)?(in.b?mechanisms::config::toggle_power:-mechanisms::config::toggle_power):0;
    if(mechanism_hw.write_toggle(command)){record_toggle_command(command);return true;}
    isolated_toggle_failed=true;record_toggle_command(999);
    const bool zero=mechanism_hw.write_toggle(0);if(!zero){owner=Owner::none;faulted=true;stop_pending=true;}return zero;
}
bool recover_driver_output(){
    Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
    if(!driver_mode()||!faulted.load())return false;
    const char* why=reason.load();
    const bool current_health=driver_health_recovery_pending();
    if(current_health&&!health_recovery_neutral())return false;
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
        mechanism_controller.stop();driver_mechanism_session=false;
        record_toggle_command(toggle_zero?0:999);
        if(!lift_zero||!toggle_zero)return false;
    }
    if(!driver_health_ready(true))return false;
    {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}
        if(!eligible()||!raw_zero()||!eligible()||(current_health&&!health_recovery_neutral()))return false;
        stop_pending=false;faulted=false;owner=Owner::driver;driver_beat=pros::millis();reason="driver";
    }
    evidence.accepted=true;continuity::ledger.resolve_global(pros::millis());
    motion_log::publish_recovery("zero/brake ACK; neutral required");
    telemetry::printf("DRIVER RECOVERY: zero and brake confirmed; neutral rearm required\n");return true;
}
bool driver_output(commissioning::DriveOutput out,bool coast){
    Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return false;}
    if(robot::motor_health::drive_fault_active()){owner=Owner::none;faulted=true;reason="motor protective fault";raw_zero();return false;}
    if(owner!=Owner::driver||!driver_mode()||faulted){raw_zero();return false;}
    if(driver_read_hold.load()){return raw_zero();}
    const auto mode=out.active&&coast?pros::MotorBrake::coast:pros::MotorBrake::brake;
    const bool lb=checked_write([&]{return hw::left.pros::MotorGroup::set_brake_mode_all(mode);});
    const bool rb=checked_write([&]{return hw::right.pros::MotorGroup::set_brake_mode_all(mode);});
    if(!lb||!rb){faulted=true;reason="brake write";continuity::ledger.note(continuity::Code::brake_write,pros::millis(),continuity::Effect::global);raw_zero();return false;}
    if(!driver_mode()){raw_zero();return false;}
    const bool l=checked_write([&]{return hw::left.pros::MotorGroup::move_voltage(out.active?out.left:0);});
    motor_health::command(6,-(out.active?out.left:0),1,pros::millis(),l);motor_health::command(4,out.active?out.left:0,1,pros::millis(),l);
    if(motor_health::drive_fault_active()){owner=Owner::none;faulted=true;reason="motor protective fault";}
    if(!l||!driver_mode()||owner!=Owner::driver||faulted){if(!l){faulted=true;reason="driver write";continuity::ledger.note(continuity::Code::drive_write,pros::millis(),continuity::Effect::global);}raw_zero();return false;}
    const bool r=checked_write([&]{return hw::right.pros::MotorGroup::move_voltage(out.active?out.right:0);});
    motor_health::command(3,-(out.active?out.right:0),1,pros::millis(),r);motor_health::command(2,out.active?out.right:0,1,pros::millis(),r);
    if(motor_health::drive_fault_active()){owner=Owner::none;faulted=true;reason="motor protective fault";}
    if(!r||!driver_mode()||owner!=Owner::driver||faulted){if(!r){faulted=true;reason="driver write";continuity::ledger.note(continuity::Code::drive_write,pros::millis(),continuity::Effect::global);}raw_zero();return false;}return true;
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
    mechanisms_ready=false; // Quarantine until a deliberate reboot/home check.
    mechanism_controller.stop();
    // Controller fault state may be latched even after a successful stop.
    // Check the actual zero-write results independently, including both outputs.
    const bool lift_zero=mechanism_hw.write_lift({});
    const bool toggle_zero=mechanism_hw.write_toggle(0);
    record_toggle_command(toggle_zero?0:999);
    if(!lift_zero||!toggle_zero){owner=Owner::none;faulted=true;stop_pending=true;continuity::ledger.note(continuity::Code::zero_unconfirmed,pros::millis(),continuity::Effect::global);}
    continuity::ledger.note(continuity::Code::mechanism_quarantine,pros::millis(),continuity::Effect::degraded);
    isolated_toggle_authorized=claw_known&&lift_zero&&toggle_zero;
    return lift_zero&&toggle_zero;
}
const char* stop_reason(){return reason.load();}
void driver_heartbeat(){driver_beat=pros::millis();}
}
bool geometryValid(int index,double lift){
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
bool pause_driver_reads(){
    if(!driver_read_budget.take(pros::millis()))return false;
    driver_read_hold=true;
    {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}if(!raw_zero())return false;}
    robot::stop_mechanisms();
    if(stop_pending.load()||faulted||owner!=Owner::driver||!driver_mode()||!driver_health_ready(true))return false;
    reason="driver read hold: neutral required";
    robot::continuity::ledger.note(robot::continuity::Code::drive_read,pros::millis(),robot::continuity::Effect::degraded);
    return true;
}
void monitor_once(void*){
    for(unsigned once=0;once<1;++once){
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
            bool mechanism_failed = false;

            {
                Lock lock(mechanism_mutex,0);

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