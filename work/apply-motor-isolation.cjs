const fs=require('fs');let s=fs.readFileSync('src/robot_runtime.cpp','utf8');
const a=s.indexOf('std::int32_t DriveMotors::move('),b=s.indexOf('namespace robot {\nbool sensors_healthy',a);let part=s.slice(a,b);
part=part.replaceAll('if(owner!=Owner::autonomous', 'if(robot::motor_health::drive_latched()){owner=Owner::none;faulted=true;reason="motor protective fault";raw_zero();return PROS_ERR;}\n    if(owner!=Owner::autonomous');
part=part.replace('const int result=pros::MotorGroup::move(command);','const int result=pros::MotorGroup::move(command);\n    for(int p:this==&hw::right?std::array<int,2>{-3,2}:std::array<int,2>{-6,4})robot::motor_health::command(p,(p<0?-1:1)*command*12000/127,1,pros::millis(),result==1&&!errno);');
part=part.replace('const int result=pros::MotorGroup::move_voltage(mv);','const int result=pros::MotorGroup::move_voltage(mv);\n    for(int p:this==&hw::right?std::array<int,2>{-3,2}:std::array<int,2>{-6,4})robot::motor_health::command(p,(p<0?-1:1)*mv,1,pros::millis(),result==1&&!errno);');
s=s.slice(0,a)+part+s.slice(b);
s=s.replace('bool driver_mechanism_session=false,auton_mechanism_session=false;','bool driver_mechanism_session=false,auton_mechanism_session=false;\nbool isolated_toggle_authorized=false,isolated_toggle_failed=false;');
s=s.replace('bool quarantine_driver_mechanisms(){','bool quarantine_driver_mechanisms(){');
let qa=s.indexOf('bool quarantine_driver_mechanisms(){'),qb=s.indexOf('bool lift_to(',qa);let q=s.slice(qa,qb);
q=q.replace('driver_mechanism_session=false;', 'const bool claw_known=mechanism_controller.status().claw_known;\n    driver_mechanism_session=false;');
q=q.replace('return lift_zero&&toggle_zero;', 'isolated_toggle_authorized=claw_known&&lift_zero&&toggle_zero;\n    return lift_zero&&toggle_zero;');
s=s.slice(0,qa)+q+s.slice(qb);
const isolated=`bool driver_isolated_toggle(mechanisms::DriverInput in,bool allowed){
    Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
    toggle_auto::cancel(); // never restart automatic color control in a quarantined session
    const bool lift_zero=mechanism_hw.write_lift({});
    if(!lift_zero){owner=Owner::none;faulted=true;stop_pending=true;return false;}
    const bool authorized=allowed&&isolated_toggle_authorized&&!isolated_toggle_failed&&!motor_health::latched(19)&&owner==Owner::driver&&!faulted&&!driver_read_hold.load()&&driver_mode()&&emergency_clear();
    const int command=authorized&&(in.b!=in.x)?(in.b?mechanisms::config::toggle_power:-mechanisms::config::toggle_power):0;
    if(mechanism_hw.write_toggle(command)){record_toggle_command(command);return true;}
    isolated_toggle_failed=true;record_toggle_command(999);
    const bool zero=mechanism_hw.write_toggle(0);if(!zero){owner=Owner::none;faulted=true;stop_pending=true;}return zero;
}
`;
s=s.replace('bool lift_to(',isolated+'bool lift_to(');fs.writeFileSync('src/robot_runtime.cpp',s);
s=fs.readFileSync('src/driver_runtime.cpp','utf8');s=s.replace('        previous_r1=allow?r1:false;', '        if(!mechanisms_available&&!driver_isolated_toggle(buttons,allow)){telemetry::printf("DRIVER STOP: isolated mechanism zero unconfirmed\\n");break;}\n        previous_r1=allow?r1:false;');fs.writeFileSync('src/driver_runtime.cpp',s);
s=fs.readFileSync('include/robot_runtime.hpp','utf8').replace('bool quarantine_driver_mechanisms();','bool quarantine_driver_mechanisms();\nbool driver_isolated_toggle(mechanisms::DriverInput input,bool allowed);');fs.writeFileSync('include/robot_runtime.hpp',s);