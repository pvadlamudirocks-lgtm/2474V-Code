const fs=require('fs');const file='src/robot_runtime.cpp';let s=fs.readFileSync(file,'utf8');
s='#include "continuity.hpp"\n'+s;
s=s.replace('struct Lock {pros::Mutex& m;explicit Lock(pros::Mutex& mutex):m(mutex){m.take(TIMEOUT_MAX);}~Lock(){m.give();}};',`using Lock=robot::continuity::Guard<pros::Mutex>;
std::atomic<bool> stop_pending{false};
void lock_timeout(const char* mutex){
 const auto id=std::strcmp(mutex,"output_mutex")==0?robot::continuity::Code::lock_output:std::strcmp(mutex,"mechanism_mutex")==0?robot::continuity::Code::lock_mechanism:robot::continuity::Code::lock_transition;
 robot::continuity::ledger.note(id,pros::millis(),robot::continuity::Effect::global);
 owner=Owner::none;faulted=true;stop_pending=true;reason="control lock timeout";
}`);
// Match function braces while ignoring strings and comments, preserving offsets.
function masked(text){return text.replace(/\/\/[^\n]*|\/\*[\s\S]*?\*\/|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*'/g,m=>' '.repeat(m.length));}
const functions=[
 ['void revoke(', ''],['void monitor(', 'monitor'],['std::int32_t DriveMotors::move(', 'PROS_ERR'],['std::int32_t DriveMotors::move_voltage(', 'PROS_ERR'],['std::int32_t DriveMotors::brake(', 'PROS_ERR'],['std::int32_t DriveMotors::set_brake_mode_all(pros::MotorBrake', 'PROS_ERR'],
 ['void initialize_robot(', ''],['void stop_mechanisms(', ''],['void disable_robot(', ''],['bool begin_autonomous(', 'false'],['static void run_lift_timing_test_impl(', ''],['void finish_autonomous(', ''],['bool begin_driver(', 'false'],['bool recover_driver_output(', 'false'],['bool driver_output(', 'false'],['bool driver_mechanisms(', 'false'],['bool quarantine_driver_mechanisms(', 'false'],['bool lift_to(', 'false'],['bool claw(bool open){Lock', 'false'],['bool toggle_for(', 'false'],
 ['bool begin() override', 'false'],['bool pinnacleOpen(', 'false'],['bool pinnacleClose(', 'false'],['void pinnacleStopMotion(', ''],['bool service(Sample&', 'false'],['bool setPose(Pose p) override', 'false'],['bool claw(bool open,Pose', 'false'],['bool recordedOpen(', 'false'],['bool recordedToggle(', 'false'],['bool motion(const Command&', 'false'],['bool lift(double target', 'false'],['void finish(const char* failure)', ''],['bool geometryValid(', 'false']];
let count=0;
for(const [marker,ret] of functions){let start=s.indexOf(marker);if(start<0)throw Error('Missing function '+marker);const mask=masked(s);let par=mask.indexOf('(',start),pd=1,pos=par+1;for(;pd&&pos<mask.length;++pos){if(mask[pos]==='(')++pd;if(mask[pos]===')')--pd;}let begin=mask.indexOf('{',pos),end=begin+1,depth=1;for(;depth&&end<mask.length;++end){if(mask[end]==='{')++depth;if(mask[end]==='}')--depth;}let body=s.slice(begin,end);
 body=body.replace(/\bLock (\w+)\((output_mutex|mechanism_mutex|transition_mutex)\);/g,(all,v,m)=>{++count;return all+(ret==='monitor'?`if(!${v}){pros::delay(5);continue;}`:`if(!${v}){lock_timeout("${m}");return${ret?' '+ret:''};}`);});s=s.slice(0,begin)+body+s.slice(end);
}
const unchecked=[...s.matchAll(/\bLock (\w+)\((output_mutex|mechanism_mutex|transition_mutex)\);(?!if\(!)/g)];if(unchecked.length)throw Error('Unchecked locks '+unchecked.map(m=>s.slice(m.index-60,m.index+120)));
fs.writeFileSync(file,s);console.log('Inserted explicit failure handling for '+count+' control locks');