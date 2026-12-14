const fs=require('fs'),path=require('path'),assert=require('assert');
const root=process.cwd(),base='C:/Users/vadla/Downloads/2474V-Competition-Final';
const allowed=new Set(['src/main.cpp','src/robot_runtime.cpp','src/telemetry_queue.cpp','project.pros']);
function walk(p){return fs.readdirSync(p,{withFileTypes:true}).flatMap(e=>e.isDirectory()?walk(path.join(p,e.name)):[path.join(p,e.name)]);}
for(const color of ['RED','BLUE']){
 for(const dir of ['src','include','firmware'])for(const old of walk(path.join(base,dir))){const rel=path.relative(base,old).replace(/\\/g,'/');if(!allowed.has(rel))assert(fs.readFileSync(path.join(root,color,rel)).equals(fs.readFileSync(old)),'Protected source changed '+color+'/'+rel);}
 assert(fs.readFileSync(color+'/src/main.cpp').equals(fs.readFileSync('RED/src/main.cpp')),'Colour dispatcher mismatch');
}
const r=fs.readFileSync('RED/src/robot_runtime.cpp','utf8');fs.mkdirSync('evidence/fixtures',{recursive:true});
function take(a,b){let i=r.indexOf(a),j=r.indexOf(b,i+a.length);assert(i>=0&&j>i,a);return r.slice(i,j);}
fs.writeFileSync('evidence/fixtures/writers_under_test.hpp',take('std::int32_t DriveMotors::move(','std::int32_t DriveMotors::brake('));
fs.writeFileSync('evidence/fixtures/drain_under_test.hpp',take('void drain_native(){','void service_pending_stop(){'));
assert(r.includes('if(robot::competition::active())return robot::competition::allowed(pros::millis());'));
assert(r.includes('deadline_(robot::competition::active()?robot::competition::limit():deadline)'));
assert(r.includes('!lift_.begin(p,pros::millis())'));
console.log('PASS exact original route/settings/alliance configuration/driver/PID/odometry/firmware preservation in RED and BLUE; actual writers/drain extracted');
