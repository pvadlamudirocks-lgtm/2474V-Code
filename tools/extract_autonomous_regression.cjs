const fs=require('fs');
function fn(source,marker){const start=source.indexOf(marker);if(start<0)throw Error(marker);const mask=source.replace(/\/\/[^\n]*|\/\*[\s\S]*?\*\/|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*'/g,m=>' '.repeat(m.length));let at=mask.indexOf('(',start)+1,d=1;for(;d;++at){if(mask[at]==='(')++d;if(mask[at]===')')--d;}const open=mask.indexOf('{',at);d=1;let end=open+1;for(;d;++end){if(mask[end]==='{')++d;if(mask[end]==='}')--d;}return source.slice(start,end);}
const main=fs.readFileSync('src/main.cpp','utf8');fs.writeFileSync('work/autonomous-regression/main_under_test.hpp',main.replace(/^#include[^\n]*\n/gm,''));
const runtime=fs.readFileSync('src/robot_runtime.cpp','utf8');fs.writeFileSync('work/autonomous-regression/entry_under_test.hpp',fn(runtime,'bool prepare_new_autonomous_period(').replace('bool prepare_new_autonomous_period(','bool entry_under_test('));
const mode=runtime.match(/const auto test_mode_ok=\[&\]\(\)\{return ([\s\S]*?);\};/);if(!mode)throw Error('mode predicate');fs.writeFileSync('work/autonomous-regression/mode_under_test.hpp','bool mode_under_test(bool stationary_preload,bool school_preload){return '+mode[1]+';}\n');
const cp=require('child_process'),crypto=require('crypto');const files=['src/main.cpp','src/robot_runtime.cpp','src/autons.cpp'];fs.writeFileSync('work/autonomous-regression/test_provenance.json',JSON.stringify(Object.fromEntries(files.map(p=>[p,crypto.createHash('sha256').update(fs.readFileSync(p)).digest('hex')])),null,2));

fs.writeFileSync('work/autonomous-regression/authored_pinnacle.hpp',fn(fs.readFileSync('src/autons.cpp','utf8'),'void pinnacle_commands('));

const marker='else if(phase==Phase::final_hold)',r=fn(runtime,marker);fs.writeFileSync('work/autonomous-regression/release_under_test.hpp',r.slice(r.indexOf('{')+1,-1));
const a=runtime.indexOf('const auto arrived=[&]'),b=runtime.indexOf('};',a)+2;if(a<0||b<2)throw Error('arrival');fs.writeFileSync('work/autonomous-regression/arrival_under_test.hpp',runtime.slice(a,b));
