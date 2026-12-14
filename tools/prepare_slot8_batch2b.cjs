const fs=require('fs');const r=fs.readFileSync('src/robot_runtime.cpp','utf8'),out='work/batch2b/fixtures';fs.mkdirSync(out,{recursive:true});function take(a,b){let i=r.indexOf(a),j=r.indexOf(b,i+a.length);if(i<0||j<i)throw Error(a);return r.slice(i,j)}
fs.writeFileSync(out+'/state.hpp',take('struct Routine::State {','bool Routine::ok()const'));
fs.writeFileSync(out+'/fast.hpp',take('bool Routine::fastPreload(','bool Routine::verifyApproach('));
fs.writeFileSync(out+'/lift.hpp',take('bool Routine::liftTo(','bool Routine::waitForLift('));
const cp=require('child_process');for(const p of ['src/main.cpp','src/competition_session.cpp','include/competition_session.hpp','src/driver_control.cpp','src/driver_runtime.cpp','include/offline_school_settings.hpp','src/chassis.cpp','include/robot_geometry.hpp','firmware/LemLib.a']){let b=cp.execFileSync('git',['show','slot8-pre-batch2b-continuous-20261212:'+p],{maxBuffer:3e7});if(!b.equals(fs.readFileSync(p)))throw Error('Protected source changed '+p)}
console.log('PASS protected activation, driver, PID/odometry, anchors/lift targets and archive');
