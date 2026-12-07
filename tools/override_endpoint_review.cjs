"use strict";
// Independent physical endpoint review. No robot I/O, tuning writes or authority.
const planner=require("./override_planner.cjs");
const {rot,pose,add,sub,heading}=planner;
function requireThat(ok,msg){if(!ok)throw Error(msg);}
function tuple(s){const raw=s.split(',').map(x=>x.trim()),a=raw.map(Number);return raw.every(x=>x.length>0)&&a.length===3&&a.every(Number.isFinite)?{x:a[0],y:a[1],h:a[2]}:null;}
function parseLog(text){
 const motions=[],stages=[];let pending=null,pendingStage=null;
 for(const line of text.split(/\r?\n/)){
  let m=line.match(/MOTION start (\S+) target=\(([^)]*)\) initial=\(([^)]*)\) timeout=(\d+) check=(pose|position|heading)/);
  if(m){if(pending){pending.valid=false;pending.reason="missing final record";motions.push(pending);}pending={name:m[1],target:tuple(m[2]),start:tuple(m[3]),timeout_ms:Number(m[4]),check:m[5]};continue;}
  m=line.match(/MOTION final (\S+) reason=(.*?) ms=(\d+) valid=([01]) last_valid=([01]) pose=\(([^)]*)\)/);
  if(m){const q=pending&&pending.name===m[1]?pending:{name:m[1],target:null,start:null,check:null};if(pending&&q!==pending){pending.valid=false;pending.reason="unmatched final";motions.push(pending);}pending=null;Object.assign(q,{reason:m[2],duration_ms:Number(m[3]),actual:tuple(m[6]),valid:m[4]==="1"&&m[5]==="1"&&!!q.start&&!!q.target&&!!tuple(m[6])});motions.push(q);continue;}
  m=line.match(/PINNACLE STAGE index=(\d+) action=(\d+) ms=(\d+) result=(.*)$/);
  if(m){if(pendingStage){pendingStage.valid=false;stages.push(pendingStage);}pendingStage={stage:Number(m[1]),action:Number(m[2]),duration_ms:Number(m[3]),result:m[4].trim()};continue;}
  m=line.match(/PINNACLE ENDPOINT index=(\d+) valid=([01]) target=\(([^)]*)\) actual=\(([^)]*)\) lift_target=(\S+) lift_actual=(\S+) moving=([01])/);
  if(m){const q=pendingStage&&pendingStage.stage===Number(m[1])?pendingStage:{stage:Number(m[1]),result:"missing stage timing"};if(pendingStage&&q!==pendingStage){pendingStage.valid=false;stages.push(pendingStage);}pendingStage=null;const lt=Number(m[5]),la=Number(m[6]);Object.assign(q,{target:tuple(m[3]),actual:tuple(m[4]),lift_target:Number.isFinite(lt)?lt:null,lift_actual:Number.isFinite(la)?la:null,moving:m[7]==="1",valid:m[2]==="1"&&!!tuple(m[4])});stages.push(q);}
 }
 if(pending){pending.valid=false;pending.reason="missing final record";motions.push(pending);}if(pendingStage){pendingStage.valid=false;stages.push(pendingStage);}
 return{motions:motions.map((r,index)=>({index,...r})),stages:stages.map((r,index)=>({index,...r}))};
}
function difference(a,b){const d=sub(a,b);return{dx:d.x,dy:d.y,distance_in:Math.hypot(d.x,d.y),heading_deg:((heading(a.h)-heading(b.h)+540)%360)-180};}
function compare(record,m,g){
 requireThat(record&&record.valid===true,"missing/invalid odometry record; never use stale final data");
 requireThat(["pose","position","heading"].includes(record.check),"unknown movement target kind");
 const start=pose(record.start,"runtime start"),target=pose(record.target,"runtime target"),actual=pose(record.actual,"runtime actual");
 const a=pose(m.physical_start_R,"physical start red dot"),b=pose(m.physical_end_R,"physical end red dot");
 requireThat(m.physical_frame==="same-fixed-axes-cw-from-y","physical start/end must share fixed axes, clockwise headings, inches");
 let offset,qualified=false;
 if(m.runtime_reference==="geometric_C_candidate")offset=g.c;
 else if(m.runtime_reference==="surveyed_offset"){requireThat(m.reference_from_R&&Number.isFinite(m.reference_from_R.x)&&Number.isFinite(m.reference_from_R.y),"explicit runtime-reference offset required");offset=m.reference_from_R;qualified=m.reference_qualified===true;}
 else throw Error("select geometric_C_candidate or surveyed_offset");
 const p0=add(a,rot(offset,a.h)),p1=add(b,rot(offset,b.h));
 const d=rot(sub(p1,p0),start.h-a.h),physical={...add(start,d),h:heading(start.h+b.h-a.h)};
 const physical_error=difference(physical,target),odom_error=difference(actual,target),odom_vs_physical=difference(actual,physical);
 if(record.check==="heading"){for(const q of [physical_error,odom_error]){q.dx=q.dy=q.distance_in=null;}}
 if(record.check==="position"){physical_error.heading_deg=odom_error.heading_deg=null;}
 return{name:record.name,check:record.check,record_index:m.record_index??null,reference:m.runtime_reference,reference_from_R:offset,reference_qualified:qualified,interpretation:qualified?"operator-declared qualified reference; physical evidence still required":"candidate comparison only, not confirmed localization error",duration_ms:record.duration_ms??null,native_reason:record.reason??null,physical_R_displacement:sub(b,a),physical_endpoint_runtime_frame:physical,target,odom_endpoint:actual,physical_minus_target:physical_error,odom_minus_target:odom_error,odom_minus_physical:odom_vs_physical,actuation_authorized:false};
}
function review(log,rows,g){
 requireThat(Array.isArray(rows)&&rows.length<=256,"invalid endpoint rows");const parsed=parseLog(log),seen=new Set();
 const results=rows.map((m,index)=>{try{requireThat(m&&typeof m==="object","missing row");let r=m.manual_record;if(!r){requireThat(Number.isInteger(m.record_index)&&m.record_index>=0&&m.record_index<parsed.motions.length,"choose exact zero-based motion record index");requireThat(!seen.has(m.record_index),"duplicate motion record index");seen.add(m.record_index);r=parsed.motions[m.record_index];}return{index,...compare(r,m,g)};}catch(e){return{index,error:e.message};}});
 const groups=new Map();for(const r of results){if(r.error)continue;const key=JSON.stringify([r.name,r.check,r.target,r.reference,r.reference_from_R,r.reference_qualified]);if(!groups.has(key))groups.set(key,[]);groups.get(key).push(r);}
 const repeatability=[...groups.values()].map(rs=>{const n=rs.length,avg={x:rs.reduce((s,r)=>s+r.physical_endpoint_runtime_frame.x,0)/n,y:rs.reduce((s,r)=>s+r.physical_endpoint_runtime_frame.y,0)/n};return{name:rs[0].name,target:rs[0].target,reference:rs[0].reference,reference_qualified:rs[0].reference_qualified,trials:n,max_physical_target_xy_error_in:rs[0].physical_minus_target.distance_in===null?null:Math.max(...rs.map(r=>r.physical_minus_target.distance_in)),max_odom_vs_physical_xy_in:Math.max(...rs.map(r=>r.odom_minus_physical.distance_in)),max_repeatability_radius_in:n>1?Math.max(...rs.map(r=>Math.hypot(r.physical_endpoint_runtime_frame.x-avg.x,r.physical_endpoint_runtime_frame.y-avg.y))):null};});
 return{results,repeatability,log_records:parsed.motions,stage_records:parsed.stages,actuation_authorized:false};
}
function template(){return{units:"in",rows:[{record_index:null,physical_frame:"same-fixed-axes-cw-from-y",physical_start_R:{x:null,y:null,h:null},physical_end_R:{x:null,y:null,h:null},runtime_reference:"geometric_C_candidate",reference_from_R:null,reference_qualified:false,notes:"Disable before measuring. R is the rigid red dot, not the claw or odometry display."}]};}
function selfTest(g){
 let checks=0;const check=(v,msg)=>{requireThat(v,"TEST FAIL: "+msg);checks++;},near=(a,b)=>Math.abs(a-b)<1e-8,throws=f=>{try{f();return false;}catch{return true;}};
 const log="MOTION start straight24 target=(0.000,24.000,0.00) initial=(0.000,0.000,0.00) timeout=5000 check=pose\nMOTION final straight24 reason=return_within_tolerance ms=1400 valid=1 last_valid=1 pose=(0.100,23.900,0.10) error_in=.14\nPINNACLE STAGE index=2 action=10 ms=400 result=complete\nPINNACLE ENDPOINT index=2 valid=1 target=(0,24,0) actual=(.1,23.9,.1) lift_target=10 lift_actual=10 moving=0\n";
 const data=parseLog(log);check(data.motions.length===1&&data.motions[0].valid,"parse complete motion");check(data.stages.length===1&&data.stages[0].valid&&data.stages[0].duration_ms===400,"parse stage timing");
 const m={record_index:0,physical_frame:"same-fixed-axes-cw-from-y",physical_start_R:{x:30,y:30,h:0},physical_end_R:{x:30,y:53,h:0},runtime_reference:"geometric_C_candidate"};
 const r=compare(data.motions[0],m,g);check(near(r.physical_minus_target.dy,-1),"physical error");check(near(r.odom_minus_physical.dy,.9),"localization error distinct");check(!r.reference_qualified&&!r.actuation_authorized,"candidate not qualified");
 const rotated={...m,physical_start_R:{x:30,y:30,h:90},physical_end_R:{x:53,y:30,h:90}};check(near(compare(data.motions[0],rotated,g).physical_minus_target.dy,-1),"rotation invariant");
 const turn={...data.motions[0],check:"heading",target:{x:0,y:0,h:90},actual:{x:0,y:0,h:90}};const p1=add({x:30,y:30},g.c),endR=sub(p1,rot(g.c,90));const turnResult=compare(turn,{...m,physical_end_R:{...endR,h:90}},g);check(near(turnResult.odom_minus_physical.distance_in,0)&&turnResult.physical_minus_target.distance_in===null,"reference rotation/heading-only");
 check(throws(()=>compare({...data.motions[0],valid:false},m,g)),"reject invalid sample");check(throws(()=>compare(data.motions[0],{...m,physical_end_R:{x:null,y:30,h:0}},g)),"reject unmeasured end");
 const incomplete=parseLog(log.split('\n')[0]);check(incomplete.motions.length===1&&!incomplete.motions[0].valid,"incomplete retained");
 const bad=parseLog(log.replace("valid=1 last_valid=1","valid=0 last_valid=1"));check(!bad.motions[0].valid,"invalid final not replaced by last valid");check(!parseLog(log.replace("(0.100,23.900,0.10)","(,23.900,0.10)")).motions[0].valid,"reject missing coordinate");
 const combined=review(log,[m,m],g);check(combined.results[1].error&&combined.repeatability[0].trials===1,"duplicate index rejected");
 check(review(log+log,[m,{...m,record_index:1}],g).repeatability[0].max_repeatability_radius_in===0,"repeatability calculation");
 check(throws(()=>compare(data.motions[0],{...m,runtime_reference:"surveyed_offset"},g)),"reject missing origin");
 check(compare({...data.motions[0],check:"position"},m,g).physical_minus_target.heading_deg===null,"point heading not prescribed");
 return checks;
}
if(require.main===module){const fs=require('node:fs'),path=require('node:path');try{
 const g=planner.geomFromHeader(fs.readFileSync(path.join(__dirname,'..','include','robot_geometry.hpp'),'utf8'));
 const [cmd,input,out,extra]=process.argv.slice(2);
 const write=(p,data)=>{requireThat(p,'output path required');fs.writeFileSync(p,JSON.stringify(data,null,2)+'\n',{flag:'wx'});};
 if(cmd==='self-test')console.log('PASS endpoint review: '+selfTest(g)+' checks');
 else if(cmd==='template')write(input,template());
 else if(cmd==='parse')write(out,parseLog(fs.readFileSync(input,'utf8')));
 else if(cmd==='review'){requireThat(extra,'review requires survey JSON, terminal log, new report JSON');const d=JSON.parse(fs.readFileSync(input,'utf8'));requireThat(d.units==='in','explicit inches required');write(extra,review(fs.readFileSync(out,'utf8'),d.rows,g));}
 else throw Error('Usage: self-test | template <new.json> | parse <log.txt> <new.json> | review <survey.json> <log.txt> <new-report.json>');
}catch(e){console.error(e.message);process.exitCode=1;}}
module.exports={parseLog,compare,review,template,selfTest};
