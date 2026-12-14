const fs=require('fs');const r=fs.readFileSync('src/robot_runtime.cpp','utf8');const dir='work/batch2a/fixtures';fs.mkdirSync(dir,{recursive:true});
function take(a,b){let i=r.indexOf(a),j=r.indexOf(b,i+a.length);if(i<0||j<i)throw Error(a);return r.slice(i,j)}
fs.writeFileSync(dir+'/state.hpp',take('struct Routine::State {','bool Routine::ok()const'));
fs.writeFileSync(dir+'/transit.hpp',take('bool Routine::verifyTransit(Pose measured,bool recover_curved){','bool Routine::verifyRetreatTransit('));
fs.writeFileSync(dir+'/sensors.hpp',take('static bool validate_sensors(bool diagnostic_reanchor){','bool sensors_healthy()'));
if(!r.includes('for(int port:{7,5})if((port!=5||hw::horizontal_tracking_required())&&!fresh('))throw Error('P5 live wiring');
if(!r.includes('(hw::horizontal_tracking_required()&&!installed(5,pros::c::E_DEVICE_ROTATION))'))throw Error('P5 startup discovery');
if(!r.includes('if(hw::horizontal_tracking_required()){\n            if(hw::horizontal.set_reversed(false)!=1)'))throw Error('P5 direction guard');
const cp=require('child_process'),base='slot8-batch1-timedrun-pre-batch2a-20261212';
function old(p){return cp.execFileSync('git',['show',base+':'+p]).toString().replace(/\r\n/g,'\n')}
for(const p of ['src/main.cpp','src/competition_session.cpp','include/competition_session.hpp','include/offline_school_settings.hpp','src/driver_control.cpp','src/driver_runtime.cpp','include/robot_geometry.hpp','firmware/LemLib.a']){
 const bytes=cp.execFileSync('git',['show',base+':'+p],{maxBuffer:3e7});if(!bytes.equals(fs.readFileSync(p)))throw Error('Protected Batch1 changed: '+p);
}
const current=fs.readFileSync('src/chassis.cpp','utf8').replace(/\r\n/g,'\n')
 .replace('#include "odometry_requirements.hpp"\n','')
 .replace(/\nnamespace hw \{\nbool horizontal_tracking_required\(\)\{[^\n]+\}\n\}\n$/,'');
if(current!==old('src/chassis.cpp'))throw Error('Chassis tuning/odometry changed');
console.log('PASS Batch1 activation/driver/routes/geometry/archive and chassis tuning/odometry byte-equivalence');
