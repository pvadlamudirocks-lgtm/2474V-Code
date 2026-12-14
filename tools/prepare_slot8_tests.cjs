const fs=require('fs'),path=require('path'),assert=require('assert');
const root=path.resolve(__dirname,'..'),out=path.join(root,'work','batch01','fixtures');
fs.mkdirSync(out,{recursive:true});
const runtime=fs.readFileSync(path.join(root,'src','robot_runtime.cpp'),'utf8');
function extract(start,end){const a=runtime.indexOf(start),b=runtime.indexOf(end,a+start.length);assert(a>=0&&b>a,start);return runtime.slice(a,b);}
fs.writeFileSync(path.join(out,'writers_under_test.hpp'),
 extract('std::int32_t DriveMotors::move(','std::int32_t DriveMotors::brake('));
fs.writeFileSync(path.join(out,'drain_under_test.hpp'),extract('void drain_native(){','void service_pending_stop(){'));
const school=fs.readFileSync(path.join(root,'include','t62_school_route.hpp'),'utf8');
fs.writeFileSync(path.join(out,'offline_school_settings.hpp'),
 fs.readFileSync(path.join(root,'include','offline_school_settings.hpp'),'utf8')
 .replace('#include "simple_auton.hpp"','#include "slot8_route_mock.hpp"'));
fs.writeFileSync(path.join(out,'school_route_under_test.hpp'),school
 .replace('#include "simple_auton.hpp"','#include "slot8_route_mock.hpp"')
 .replace('#include "telemetry_queue.hpp"',''));
assert(runtime.includes('if(robot::competition::active())return robot::competition::allowed(pros::millis());'));
assert(runtime.includes('started_=robot::competition::active()?robot::competition::started():pros::millis();'));
assert(runtime.includes('Routine::State state{port,robot::competition::active()?robot::competition::started():port.now(),deadline};'));
assert(runtime.includes('runPractice(competition::name(profile),start,competition::duration(profile),body,true);'));
assert(runtime.includes('if(!auton_mode()||(strict_overlap_&&!strictModeOk())||!emergency_clear()||faulted||stop_pending.load())return false;'));
assert(runtime.includes('qualified_field_||pros::competition::is_field_control()||!strictModeOk()'));
// Batch 2A: exact motion and release retained after removing timing-only scopes.
const cp=require('child_process');
function baseline(file){return cp.execFileSync('git',['show','slot8-frozen-20261212:'+file],{cwd:root,maxBuffer:2e7}).toString().replace(/\r\n/g,'\n');}
const oldR=baseline('src/robot_runtime.cpp'),newR=runtime.replace(/\r\n/g,'\n');
for(const [start,end] of [['bool Routine::move(Command c){','bool Routine::moveToPoint('],['bool Routine::openClaw(','bool Routine::toggleFor(']]){
 const body=s=>s.slice(s.indexOf(start),s.indexOf(end,s.indexOf(start)))
 .replace(/\n    State::Operation operation\{s_,"[^"]+"\};/g,'')
 .replace(/    telemetry::printf\("SIMPLE OP TARGET[^;]+;\n/g,'');
 assert.strictEqual(body(newR),body(oldR),'Protected runtime behavior changed: '+start);
}
// Explicit new candidate prefix; all post-preload movements and releases remain unchanged.
const oldSchool=cp.execFileSync('git',['show','slot8-pre-batch2b-continuous-20261212:include/t62_school_route.hpp'],{cwd:root}).toString().replace(/\r\n/g,'\n');
const suffix='    if(!r.verifyPose(preload))return;';
const routeSuffix=s=>{s=s.replace(/\r\n/g,'\n');return s.slice(s.indexOf(suffix),s.indexOf('inline void preloadFallback')).trim();};
assert.strictEqual(routeSuffix(school),routeSuffix(oldSchool),'Post-approach scoring/Stack1 route changed');
const b2a=cp.execFileSync('git',['show','slot8-batch2a-tested-20261212:include/t62_school_route.hpp'],{cwd:root}).toString().replace(/\r\n/g,'\n');
const norm=s=>s.replace(/\s+/g,'');
const expected=b2a.slice(b2a.indexOf('    telemetry::printf("T75 WALL EXIT'),b2a.indexOf(suffix));
let fallback=school.slice(school.indexOf('    telemetry::printf("T75 WALL EXIT'),school.indexOf(suffix));
const curved=fallback.indexOf('    if(stage==3&&preload_variant==2) {'), segmented=fallback.indexOf('    } else {',curved), end=fallback.indexOf('    if(!r.verifyTransit(staging,false))');
assert(curved>0&&segmented>curved&&end>segmented);
const segmentBlock=fallback.slice(segmented+'    } else {'.length,end);
const close=segmentBlock.lastIndexOf('    }');
fallback=fallback.slice(0,curved)+segmentBlock.slice(0,close)+fallback.slice(end);
fallback=fallback.replace('verifyTransit(staging,false)','verifyTransit(staging)');
fallback=fallback.slice(0,fallback.lastIndexOf('    }'));
assert.strictEqual(norm(fallback),norm(expected),'Segmented fallback changed');
console.log('PASS actual source: native motion/release unchanged, segmented fallback equivalent, post-approach route unchanged');
