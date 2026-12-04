const fs=require('fs'),cp=require('child_process'),crypto=require('crypto');
const sha=b=>crypto.createHash('sha256').update(b).digest('hex');
const ref='e042282969a7b6606201c83f34c71656db6230fc';
if(process.argv.includes('--cached')){
 const old=JSON.parse(fs.readFileSync('work/rapid-preservation-comparison.json'));
 if(old.ref!==ref)throw Error('Wrong baseline cache');
 for(const r of old.rows)if(sha(fs.readFileSync(r.file))!==r.current_sha256)throw Error('Source changed since baseline comparison '+r.file);
 for(const f of ['src/chassis.cpp','src/driver_control.cpp','include/driver_heading_hold.hpp','src/mechanisms.cpp','include/pinnacle_config.hpp'])if(old.rows.find(r=>r.file===f)?.status!=='BYTE_IDENTICAL')throw Error('Protected change '+f);
 for(const f of ['src/main.cpp','src/driver_runtime.cpp','src/autons.cpp','src/auton_commands.cpp','src/optical_toggle.cpp'])if(old.rows.find(r=>r.file===f)?.status!=='LOGGING_CALLS_ONLY')throw Error('Unexpected behavioral change '+f);
 if(!fs.readFileSync('src/robot_runtime.cpp','utf8').includes('CONTINUOUS_CAL_RECORDER_V1'))throw Error('Missing continuous recorder');
 console.log('PASS all '+old.rows.length+' current hashes match completed baseline comparison; protected tuning/driver/header unchanged; V8/lifecycle edits logging-only; local continuous recorder retained.');process.exit(0);
}
const files=cp.execFileSync('git',['ls-tree','-r','--name-only',ref],{encoding:'utf8'}).trim().split('\n').filter(p=>/^(src|include|firmware|static|vendor)\//.test(p));
const logs=new Set(['src/main.cpp','src/driver_runtime.cpp','src/autons.cpp','src/auton_commands.cpp','src/optical_toggle.cpp']);
const norm=s=>s.replaceAll('\r\n','\n').replace('#include "telemetry_queue.hpp"\n','').replaceAll('telemetry::printf','std::printf');
const rows=files.map(file=>{const before=cp.execFileSync('git',['show',ref+':'+file],{maxBuffer:100*1024*1024});const after=fs.readFileSync(file);return {file,baseline_sha256:sha(before),current_sha256:sha(after),status:before.equals(after)?'BYTE_IDENTICAL':logs.has(file)&&norm(before.toString())===norm(after.toString())?'LOGGING_CALLS_ONLY':'REVIEWED_INFRASTRUCTURE_CHANGE'};});
fs.writeFileSync('work/rapid-preservation-comparison.json',JSON.stringify({ref,rows},null,2));
for(const f of ['src/chassis.cpp','src/driver_control.cpp','include/driver_heading_hold.hpp','src/mechanisms.cpp','include/pinnacle_config.hpp']){const r=rows.find(r=>r.file===f);if(!r||r.status!=='BYTE_IDENTICAL')throw Error('Protected change '+f);}
for(const f of logs){if(rows.find(r=>r.file===f)?.status!=='LOGGING_CALLS_ONLY')throw Error('Unexpected behavioral diff '+f);}
const preserved=fs.readFileSync('src/robot_runtime.cpp','utf8').includes('CONTINUOUS_CAL_RECORDER_V1');if(!preserved)throw Error('Missing continuous recorder');
console.log('PASS protected configuration and driver math byte-identical; main/driver runtime/autonomous/Optical changes logging-only; continuous recorder retained. Files checked='+rows.length);