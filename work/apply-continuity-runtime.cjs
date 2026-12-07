const fs=require('fs');let s=fs.readFileSync('src/robot_runtime.cpp','utf8');
s=s.replace('return l&&r&&lb&&rb;','const bool stopped=l&&r&&lb&&rb;\n    if(!stopped){owner=Owner::none;faulted=true;stop_pending=true;robot::continuity::ledger.note(robot::continuity::Code::zero_unconfirmed,pros::millis(),robot::continuity::Effect::global);}\n    return stopped;');
s=s.replace('void revoke(const char* why,bool latch){','void revoke(const char* why,bool latch){\n    owner=Owner::none; // revoke authority before any potentially contended stop acquisition\n    const auto id=std::strcmp(why,"driver heartbeat")==0?robot::continuity::Code::heartbeat:std::strcmp(why,"disabled")==0||std::strcmp(why,"competition mode")==0?robot::continuity::Code::mode:robot::continuity::Code::safety;\n    robot::continuity::ledger.note(id,pros::millis(),latch?robot::continuity::Effect::global:robot::continuity::Effect::local);');
s=s.replace('void monitor(void*){\n    for(;;){',`void service_pending_stop(){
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
void monitor(void*){
    for(;;){
        service_pending_stop();`);
// Normal background contention is a deferred observation, not a hardware fault.
const a=s.indexOf('void monitor('),b=s.indexOf('\n}\nstd::int32_t DriveMotors',a);let mon=s.slice(a,b).replaceAll('Lock transition(transition_mutex);','Lock transition(transition_mutex,0);').replaceAll('Lock lock(mechanism_mutex);','Lock lock(mechanism_mutex,0);');s=s.slice(0,a)+mon+s.slice(b);
s=s.replace('ready=true;reason="ready";\n    static pros::Task service(monitor,nullptr,"robot safety/mechanisms");(void)service;',`static pros::Task service(monitor,nullptr,"robot safety/mechanisms");
    if(!static_cast<pros::c::task_t>(service)){ready=false;faulted=true;reason="safety task creation";robot::continuity::ledger.note(robot::continuity::Code::task_required,pros::millis(),robot::continuity::Effect::global);return;}
    ready=true;reason="ready";`);
s=s.replace('const bool stopped=mechanism_controller.stop();\n    record_toggle_command(stopped?0:999);',`mechanism_controller.stop();
    const bool lift_zero=mechanism_hw.write_lift({});const bool toggle_zero=mechanism_hw.write_toggle(0);
    if(!lift_zero||!toggle_zero){owner=Owner::none;faulted=true;stop_pending=true;robot::continuity::ledger.note(robot::continuity::Code::zero_unconfirmed,pros::millis(),robot::continuity::Effect::global);}
    record_toggle_command(toggle_zero?0:999);`);
s=s.replace('revoke("transition",false);drain_native();\n    // An autonomous latch','revoke("transition",false);drain_native();\n    if(stop_pending.load()){reason="driver entry stop pending";return false;}\n    // An autonomous latch');
s=s.replace('if(owner!=Owner::driver||!driver_mode()||!faulted.load())return false;\n    const char* why=reason.load();\n    if(std::strcmp(why,"driver write")!=0&&std::strcmp(why,"brake write")!=0)return false;\n    const auto eligible=[](){return owner==Owner::driver&&driver_mode()&&pros::millis()-driver_beat.load()<=100u;};',`if(!driver_mode()||!faulted.load())return false;
    const char* why=reason.load();
    if(!continuity::recoverable(why,owner==Owner::driver,owner==Owner::none))return false;
    const auto recovery_id=std::strcmp(why,"driver heartbeat")==0?continuity::Code::heartbeat:std::strcmp(why,"driver write")==0?continuity::Code::drive_write:continuity::Code::brake_write;
    struct RecoveryEvidence{continuity::Code id;bool accepted=false;~RecoveryEvidence(){continuity::ledger.recovery(id,accepted);}} evidence{recovery_id};
    const auto eligible=[](){return (owner==Owner::driver||owner==Owner::none)&&driver_mode()&&emergency_clear()&&pros::millis()-driver_beat.load()<=100u;};`);
s=s.replace('faulted=false;driver_beat=pros::millis();reason="driver";\n    }\n    motion_log::publish_recovery',`stop_pending=false;faulted=false;owner=Owner::driver;driver_beat=pros::millis();reason="driver";
    }
    evidence.accepted=true;continuity::ledger.resolve(recovery_id,pros::millis());
    motion_log::publish_recovery`);
// A failed mechanism stop must remain a global stop until zero has been acknowledged.
s=s.replace('return lift_zero&&toggle_zero;\n}',`if(!lift_zero||!toggle_zero){owner=Owner::none;faulted=true;stop_pending=true;continuity::ledger.note(continuity::Code::zero_unconfirmed,pros::millis(),continuity::Effect::global);}
    continuity::ledger.note(continuity::Code::mechanism_quarantine,pros::millis(),continuity::Effect::degraded);
    return lift_zero&&toggle_zero;
}`);
// Recheck revocation between side writes, including watchdog/lock failure, not just competition mode.
s=s.replace('if(!l||!driver_mode()){if(!l){faulted=true;reason="driver write";}','if(!l||!driver_mode()||owner!=Owner::driver||faulted){if(!l){faulted=true;reason="driver write";continuity::ledger.note(continuity::Code::drive_write,pros::millis(),continuity::Effect::global);}')
.replace('if(!r||!driver_mode()){if(!r){faulted=true;reason="driver write";}','if(!r||!driver_mode()||owner!=Owner::driver||faulted){if(!r){faulted=true;reason="driver write";continuity::ledger.note(continuity::Code::drive_write,pros::millis(),continuity::Effect::global);}')
.replace('if(!lb||!rb){faulted=true;reason="brake write";','if(!lb||!rb){faulted=true;reason="brake write";continuity::ledger.note(continuity::Code::brake_write,pros::millis(),continuity::Effect::global);');
// A false state may have been produced while waiting for the mechanism owner lock.
s=s.replace('if(!allowed||owner!=Owner::driver||(pinnacle::config::calibration_only&&!driver_mode())){','if(!allowed||owner!=Owner::driver||faulted||!driver_mode()){');
// Stop both outputs even if the first stop fails (avoid short-circuit suppression).
s=s.replace('else ok=mechanism_hw.write_lift({})&&mechanism_hw.write_toggle(0);','else {const bool l=mechanism_hw.write_lift({});const bool t=mechanism_hw.write_toggle(0);ok=l&&t;}');
fs.writeFileSync('src/robot_runtime.cpp',s);