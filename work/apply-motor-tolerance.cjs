const fs=require('fs');let s=fs.readFileSync('src/robot_runtime.cpp','utf8');s='#include "motor_health.hpp"\n'+s;
s=s.replace('std::atomic<bool> stop_pending{false};','std::atomic<bool> stop_pending{false};\nstd::atomic<bool> driver_read_hold{false};robot::motor_health::ReadBudget driver_read_budget;');
s=s.replace('void route_recorder(void*){','void route_recorder(void*){');s=s.replace('const unsigned now = pros::millis();\n\n        if(now-status_at', 'const unsigned now = pros::millis();\n        robot::motor_health::sample_next(now);\n\n        if(now-status_at');
s=s.replace('for(int port:{6,4,3,2}){\n        errno=0;', 'for(int port:{6,4,3,2}){\n        if(robot::motor_health::latched(port)){reason="motor protective fault";return false;}\n        errno=0;');
s=s.replace('const auto bits=pros::c::motor_get_faults(port);\n\n        if(errno)', 'const auto bits=pros::c::motor_get_faults(port);\n        robot::motor_health::danger(port,bits,!errno);\n\n        if(errno)');
// Request correlation is observed, never used as proof of a healthy motor.
s=s.replace('left_command=right_command=0;', 'robot::motor_health::command(6,0,1,pros::millis(),l);robot::motor_health::command(4,0,1,pros::millis(),l);robot::motor_health::command(3,0,1,pros::millis(),r);robot::motor_health::command(2,0,1,pros::millis(),r);\n    left_command=right_command=0;');
let a=s.indexOf('bool driver_output('),b=s.indexOf('bool driver_mechanisms(',a);let body=s.slice(a,b);
body=body.replace('if(owner!=Owner::driver||!driver_mode()||faulted)', 'if(robot::motor_health::drive_latched()){owner=Owner::none;faulted=true;reason="motor protective fault";raw_zero();return false;}\n    if(owner!=Owner::driver||!driver_mode()||faulted)');
body=body.replace('const auto mode=out.active', 'if(driver_read_hold.load()){return raw_zero();}\n    const auto mode=out.active');
body=body.replace('if(!l||!driver_mode()', 'motor_health::command(6,-(out.active?out.left:0),1,pros::millis(),l);motor_health::command(4,out.active?out.left:0,1,pros::millis(),l);\n    if(!l||!driver_mode()');
body=body.replace('if(!r||!driver_mode()', 'motor_health::command(3,-(out.active?out.right:0),1,pros::millis(),r);motor_health::command(2,out.active?out.right:0,1,pros::millis(),r);\n    if(!r||!driver_mode()');s=s.slice(0,a)+body+s.slice(b);
s=s.replace('if(!allowed||owner!=Owner::driver||faulted||!driver_mode()){','if(!allowed||driver_read_hold.load()||owner!=Owner::driver||faulted||!driver_mode()){');
const helper=`bool pause_driver_reads(){
    if(!driver_read_budget.take(pros::millis()))return false;
    driver_read_hold=true;
    {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}if(!raw_zero())return false;}
    robot::stop_mechanisms();
    if(stop_pending.load()||faulted||owner!=Owner::driver||!driver_mode()||!driver_health_ready())return false;
    reason="driver read hold: neutral required";
    robot::continuity::ledger.note(robot::continuity::Code::drive_read,pros::millis(),robot::continuity::Effect::degraded);
    return true;
}
`;
s=s.replace('void monitor(void*){',helper+'void monitor(void*){');
s=s.replace('const bool driver_ok=mode!=Owner::driver',`if(mode==Owner::driver&&!driver_health_ok){const char* why=reason.load();const bool read_error=std::strcmp(why,"motor communication")==0||std::strcmp(why,"motor temperature read")==0||std::strcmp(why,"motor current read")==0;if(read_error&&!driver_read_hold.load()&&pause_driver_reads())driver_health_ok=true;}
                const bool driver_ok=mode!=Owner::driver`);
s=s.replace('bool driver_mechanisms_available(){',`bool driver_telemetry_paused(){return driver_read_hold.load();}
bool resume_driver_telemetry(bool neutral){
    if(!neutral||!driver_read_hold.load())return false;
    Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
    if(owner!=Owner::driver||faulted||stop_pending.load()||!driver_mode()||!emergency_clear()||!driver_health_ready())return false;
    Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}
    if(!raw_zero()||!driver_mode()||!emergency_clear()||owner!=Owner::driver||faulted)return false;
    driver_read_hold=false;reason="driver";continuity::ledger.resolve(continuity::Code::drive_read,pros::millis());continuity::ledger.recovery(continuity::Code::drive_read,true);
    return true;
}
bool driver_mechanisms_available(){`);
s=s.replace('faulted=false;driver_beat=pros::millis();owner=Owner::driver;', 'driver_read_hold=false;driver_read_budget={};faulted=false;driver_beat=pros::millis();owner=Owner::driver;');
fs.writeFileSync('src/robot_runtime.cpp',s);
s=fs.readFileSync('src/driver_runtime.cpp','utf8');s=s.replace('if(!driver_output(output,',`if(driver_telemetry_paused()){
            armed=false;policy.reset();heading.reset();previous_r1=previous_down=false;
            resume_driver_telemetry(ok&&!a&&mechanism_input_ok&&std::abs(input.forward)<=5&&std::abs(input.turn)<=5&&!l1&&!l2&&!r1&&!down&&!b&&!x);
            output={}; // release is followed by the existing policy's neutral rebase
        }
        if(!driver_output(output,`);fs.writeFileSync('src/driver_runtime.cpp',s);
s=fs.readFileSync('include/robot_runtime.hpp','utf8').replace('void driver_heartbeat();','void driver_heartbeat();\nbool driver_telemetry_paused();\nbool resume_driver_telemetry(bool neutral);');fs.writeFileSync('include/robot_runtime.hpp',s);
s=fs.readFileSync('src/mechanisms_pros_adapter.cpp','utf8');s='#include "motor_health.hpp"\n'+s;s=s.replace('const int ef=errno;','const int ef=errno;motor_health::danger(s.port,faults,!ef);');s=s.replace('!(ef||et||ec));','!(ef||et||ec))&&!motor_health::latched(s.port);');
s=s.replace('const bool a=write(top_,r::lift_top.command_sign),b=write(left_,r::lift_left.command_sign),c=write(right_,r::lift_right.command_sign);',`const bool a=write(top_,r::lift_top.command_sign),b=write(left_,r::lift_left.command_sign),c=write(right_,r::lift_right.command_sign);
    motor_health::command(13,-out.value,out.velocity?2:1,pros::millis(),a);motor_health::command(14,out.value,out.velocity?2:1,pros::millis(),b);motor_health::command(15,-out.value,out.velocity?2:1,pros::millis(),c);`);
s=s.replace('if(!success)ok([&]{return toggle_.move_voltage(0);});','motor_health::command(19,cmd*12000/127,1,pros::millis(),success);\n    if(!success)ok([&]{return toggle_.move_voltage(0);});');fs.writeFileSync('src/mechanisms_pros_adapter.cpp',s);