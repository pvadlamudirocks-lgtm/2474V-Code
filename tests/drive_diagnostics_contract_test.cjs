// Read-only regression checks against the pre-instrumentation snapshot.
// Usage: node tests/drive_diagnostics_contract_test.cjs <backup directory>
const fs=require('fs'),path=require('path'),crypto=require('crypto'),assert=require('assert');
const backup=process.argv[2];assert(backup,'Pass the pre-edit backup directory');
const read=p=>fs.readFileSync(p,'utf8').replace(/^\uFEFF/,'').replace(/\r\n/g,'\n');
const files=['src/main.cpp','src/subsystems.cpp','src/claw_distance.cpp','patches/EZ-Template/drive.cpp','include/EZ-Template/navigation_hooks.hpp'];
for(const p of files){
 let s=read(p),before=read(path.join(backup,'project',p));
 s=s.replace('#include "drive_diagnostics.hpp"\n','');
 if(p==='src/main.cpp'){
  s=s.split('\n').filter(l=>!l.includes('drive_diagnostics::input(')&&!l.includes('drive_diagnostics::background_update(')&&!l.includes('drive_diagnostics::end();')&&!l.includes('drive_diagnostics::begin();')&&!l.includes('drive_diagnostics::loop_complete(')&&!l.includes('const unsigned diagnostic_loop_start =')).join('\n');
  s=s.replace('SHOW_LIFT_TELEMETRY_SCREEN && (!drive_diagnostics::suppress_periodic() || !lift_request_accepted)','SHOW_LIFT_TELEMETRY_SCREEN');
 }
 if(p==='src/subsystems.cpp')s=s.replace('  if (drive_diagnostics::suppress_periodic() && lift_mode()!=LiftMode::Fault && arm_mode()!=ArmMode::Fault) return;\n','');
 if(p==='src/claw_distance.cpp')s=s.replace('  // Keep sampling and real error reports; suppress only healthy/unconfigured chatter.\n  if(drive_diagnostics::suppress_periodic() && (copy.status==Status::Unconfigured ||\n      copy.status==Status::Valid || copy.status==Status::NoObject)) return;\n','');
 if(p==='include/EZ-Template/navigation_hooks.hpp')s=s.replace('// Observation AFTER each existing move_voltage call. No hardware reads, output,\n// waits, allocation or locks in this callback. Implemented by drive_diagnostics.cpp.\nvoid drive_motor_write_observe(Drive*, int signed_port, int millivolts, int result, int error) noexcept;\n','');
 if(p==='patches/EZ-Template/drive.cpp'){
  s=s.replace('#include <cerrno>\n','');
  for(const side of ['left','right']){
   const observed=`    if (!pto_check(i)) {\n      const auto result = i.move_voltage(${side} * (12000.0 / 127.0)); // Original output expression unchanged.\n      const int write_error = errno;\n      drive_motor_write_observe(this, i.get_port(), static_cast<int>(${side} * (12000.0 / 127.0)), result, write_error);\n      errno = write_error; // Observation must preserve the motor API's errno.\n    }`;
   assert(s.includes(observed),'Exact original motor expression and post-write observation');
   s=s.replace(observed,`    if (!pto_check(i)) i.move_voltage(${side} * (12000.0 / 127.0));  // If the motor is in the pto list, don't do anything to the motor.`);
  }
 }
 assert.strictEqual(s,before,'Unrelated source changed: '+p);console.log('PASS behavior-preserving diff: '+p);
}
const allowed=new Set([...files,'firmware/EZ-Template.a']);
const manifest=JSON.parse(read(path.join(backup,'manifest.json')));
for(const e of manifest){assert(fs.existsSync(e.path),'Missing baseline file '+e.path);if(!allowed.has(e.path))assert.strictEqual(crypto.createHash('sha256').update(fs.readFileSync(e.path)).digest('hex'),e.sha256,'Unexpected edit '+e.path);}
console.log('PASS baseline inventory: '+manifest.length+' files; only allowed files changed');
const lem=JSON.parse(read(path.join(backup,'lemlib-readonly-hashes.json')));
for(const e of lem)assert.strictEqual(crypto.createHash('sha256').update(fs.readFileSync(path.join('C:/Users/vadla/Downloads/2474V-LemLib-2E',e.path))).digest('hex'),e.sha256,'LemLib changed '+e.path);
console.log('PASS LemLib unchanged: '+lem.length+' source/header hashes');
const source=read('src/drive_diagnostics.cpp'),main=read('src/main.cpp');
const hook=source.slice(source.indexOf('void ez::drive_motor_write_observe'),source.indexOf('namespace drive_diagnostics {'));
assert(!/printf|move_voltage|move_velocity|\.take\(|pros::delay|pros::Task|new |malloc/.test(hook),'Observer contains blocking/output operation');
assert(hook.includes('compare_exchange_strong')&&hook.includes('return;'));
assert(!/\.move_voltage\(|\.move_velocity\(|pros::Task|\.reset\(|\.set_reversed\(/.test(source),'Sampler must not mutate hardware or create task');
assert(source.includes('static_cast<double>(read_at-c.at)'),'Command age must use post-snapshot time');
assert(main.includes('odom_display_mutex.give();\n    drive_diagnostics::background_update();'),'Sampler outside display mutex');
assert(/ez::Drive chassis\([\s\S]*?2\.75/.test(main));
for(const type of ['CONFIG','INPUT','MOTOR','PERF','HEALTH','BATTERY','STATE']){
 const line=source.match(new RegExp('"EZ_DRIVE type='+type+' [^"\n]+'));assert(line,'Missing schema '+type);
 const keys=[...line[0].matchAll(/(?:^| )([A-Za-z0-9_]+)=/g)].map(m=>m[1]);assert.equal(keys.length,new Set(keys).size,'Duplicate keys '+type);
}
console.log('PASS read-only observer/sampler and record schema contracts');
console.log('Software/source checks only: no physical timing, delivery or sensor accuracy claim.');
