'use strict';
const fs=require('fs'),path=require('path'),crypto=require('crypto');
const names=['preload_clearance','preload_score_lift','preload_score_pose','goal_base','goal_retreat','safe_lower','safe_turn','loader_collection','stack_extraction','stack_clearance','stack_score_lift','unloaded_raise_start','unloaded_raise_end','unloaded_lower_start','unloaded_lower_end','loaded_raise_start','loaded_raise_end','loaded_lower_start','loaded_lower_end','claw_open_start','claw_open_end','claw_close_start','claw_close_end','driver_lower_preset','distance_optional'];
const fields=line=>Object.fromEntries([...line.matchAll(/([A-Za-z_]\w*)=([^\s,]+)/g)].map(m=>[m[1],m[2]]));
const number=x=>x===undefined||x===''?NaN:Number(x);
const finitePose=c=>['x','y','h','lift','ms'].every(k=>Number.isFinite(c[k]));
const wrap=h=>((h+180)%360+360)%360-180;
function relative(a,b){const h=a.h*Math.PI/180,dx=b.x-a.x,dy=b.y-a.y;return {forward:dx*Math.sin(h)+dy*Math.cos(h),right:dx*Math.cos(h)-dy*Math.sin(h),heading:wrap(b.h-a.h)};}
function analyze(text){
 let session=0,legacyMode='unknown';const captures=[],oldWaypoints=[],details=new Map(),legacySamples=new Map(),seen=new Map(),conflicts=new Set(),undo=[],issues=[],legacy=[],stats=[];
 for(const [index,raw] of text.split(/\r?\n/).entries()){
  const line=raw.trim();if(!line)continue;
  if(/[\uFFFD\x00-\x08\x0b\x0c\x0e-\x1f]/.test(line)){issues.push({line:index+1,reason:'corrupted serial line'});continue;}
  if((line.match(/RAPID_CAPTURE|ROUTE (?:WAYPOINT|SAMPLE|DETAIL|RANGE)|CAL_SAMPLE/g)||[]).length>1){issues.push({line:index+1,reason:'interleaved/multiple record markers'});continue;}
  if(line.startsWith('LOG_RESYNC')){issues.push({line:index+1,reason:'firmware resynchronized after incomplete output'});continue;}
  if(line.startsWith('ROUTE START')){++session;continue;}
  const f=fields(line);
  if(line.startsWith('CAL_PROMPT')){legacyMode=f.mode||legacyMode;continue;}
  if(line.startsWith('CAL_SAMPLE,')){const p=line.split(',');legacySamples.set(`${session}:${p[1]}:${p[2]}:${p[3]}`,{...f,ms:number(p[4])});continue;}
  if(line.startsWith('CAL_EVENT,')){
   const p=line.split(','),s=legacySamples.get(`${session}:${p[1]}:${p[2]}:${p[3]}`),event=number(p[3]);
   const timing={raise_unloaded:'unloaded_raise',lower_unloaded:'unloaded_lower',raise_loaded:'loaded_raise',lower_loaded:'loaded_lower',claw_open:'claw_open',claw_close:'claw_close'};
   const name=timing[legacyMode]?timing[legacyMode]+(event===0?'_start':'_end'):`${legacyMode}_${f.name}`;
   captures.push({kind:'legacy',source:`${session}:legacy:${p[1]}:${p[2]}:${p[3]}:${f.ms}`,session,trial:`legacy-${p[1]}-${p[2]}`,id:event,ms:number(f.ms),step:event,name,accepted:f.accepted==='1',reason:s?'legacy event':'missing CAL_SAMPLE',x:number(s?.x),y:number(s?.y),h:number(s?.h),lift:number(s?.lift),claw_command:s?.claw_command,stationary:s?.stationary==='1',line:index+1,detail:s});continue;
  }
  if(line.startsWith('LOG_STATS')){stats.push(f);continue;}
  if(line.startsWith('ROUTE DETAIL')){details.set(`${session}:${f.id}:${f.ms}`,f);continue;}
  if(line.startsWith('ROUTE WAYPOINT')){oldWaypoints.push({session,...f,line:index+1});continue;}
  if(line.startsWith('RAPID_UNDO')){undo.push(`${session}:${f.trial}:${f.id}`);continue;}
  if(line.startsWith('CAL_RELATIVE')||line.startsWith('CAL_DISTANCE_RESULT')){legacy.push({type:line.split(',')[0],...f,line:index+1});continue;}
  if(!line.startsWith('RAPID_CAPTURE'))continue;
  const key=`${session}:${f.trial}:${f.id}`;
  if(seen.has(key)){if(seen.get(key)!==line)conflicts.add(key);issues.push({line:index+1,reason:seen.get(key)===line?'duplicate capture':'conflicting duplicate capture',source:key});continue;}
  seen.set(key,line);
  const c={source:key,session,trial:number(f.trial),id:number(f.id),ms:number(f.ms),step:number(f.step),name:f.name||'unknown',accepted:f.accepted==='1',reason:(line.match(/reason=(.*?)(?= x=|$)/)||[])[1]||'missing reason',x:number(f.x),y:number(f.y),h:number(f.h),lift:number(f.lift),claw_command:f.claw_command,stationary:f.stationary==='1',line:index+1};
  if(!finitePose(c)||!Number.isInteger(c.id)||c.id<=0){c.accepted=false;c.reason='missing/invalid numeric capture';}
  captures.push(c);
 }
 for(const old of oldWaypoints)if(!captures.some(c=>c.session===old.session&&c.id===number(old.id)&&c.ms===number(old.ms))){captures.push({source:`${old.session}:legacy-free:${old.id}`,session:old.session,trial:0,id:number(old.id),ms:number(old.ms),step:0,name:'free',accepted:old.valid==='1',reason:'legacy free waypoint',x:number(old.x),y:number(old.y),h:number(old.h),lift:number(old.lift),claw_command:old.claw,stationary:false,line:old.line});}
 for(const c of captures){
  if(conflicts.has(c.source)){c.accepted=false;c.reason='conflicting duplicate capture';}
  c.undone=undo.includes(c.source);c.detail=c.detail||details.get(`${c.session}:${c.id}:${c.ms}`);
  const d=c.detail;
  c.raw_valid=c.kind==='legacy'?!!d&&d.valid==='1'&&d.raw_errors==='0/0/0/0'&&['p5','p7','p16','imu'].every(k=>Number.isFinite(number(d[k])))&&d.rpm?.split('/').length===4&&d.rpm.split('/').every(x=>Number.isFinite(number(x))):!!d&&d.raw_errors==='0/0/0/0'&&d.rpm_errors==='0/0/0/0'&&['p5_cdeg','p7_cdeg','p16_cdeg','imu_deg','rpm6','rpm4','rpm3','rpm2'].every(k=>Number.isFinite(number(d[k])));
  c.usable=c.accepted&&!c.undone&&c.raw_valid&&finitePose(c);
  if(!c.session){c.usable=false;issues.push({source:c.source,reason:'missing ROUTE START session boundary; no recommendation'});}
  if(!d)issues.push({line:c.line,source:c.source,reason:'missing matching raw detail (id AND timestamp)'});
  else if(!c.raw_valid)issues.push({line:c.line,source:c.source,reason:'invalid raw sensor/motor detail'});
 }
 const sessions=new Map();for(const c of captures.filter(c=>c.kind!=='legacy')){if(!sessions.has(c.session))sessions.set(c.session,new Set());sessions.get(c.session).add(c.id);}
 for(const [session,ids] of sessions){let last=0;for(const id of [...ids].filter(Number.isFinite).sort((a,b)=>a-b)){if(id>last+1)issues.push({source:`session ${session}`,reason:`missing capture IDs ${last+1}..${id-1}`});last=Math.max(last,id);}}
 for(const key of ['dropped','truncated','write_failures']){const values=stats.map(s=>number(s[key])).filter(Number.isFinite),max=values.length?Math.max(...values):0;if(max)issues.push({reason:`firmware ${key} counter observed ${max}; records may be incomplete`});}
 const groups=new Map(),guidedGroups=new Set();for(const c of captures)if(c.kind!=='legacy'&&names.includes(c.name)){const key=`${c.session}:${c.trial}`;guidedGroups.add(key);groups.set(key,new Map());}
 for(const c of captures.filter(c=>c.usable)){const key=`${c.session}:${c.trial}`;if(!groups.has(key))groups.set(key,new Map());groups.get(key).set(c.name,c);}
 const pairs=[],timings=[],recommendations=[],missing=[];
 for(const [group,items] of groups){
  if(guidedGroups.has(group))for(const name of names)if(!items.has(name))missing.push({group,name,optional:name==='distance_optional'});
  for(const [a,b] of [['goal_base','preload_score_pose'],['preload_score_pose','goal_retreat'],['preload_score_pose','safe_lower'],['preload_score_pose','safe_turn'],['loader_collection','stack_extraction']]){
   if(!items.has(a)||!items.has(b))continue;const first=items.get(a),last=items.get(b),r=relative(first,last);
   pairs.push({group,from:a,to:b,source_from:first.source,source_to:last.source,...r,positive_backoff:-r.forward,straight_diagnostic:Math.abs(r.heading)<=2&&Math.abs(r.right)<=.5,qualified:false});
  }
  for(const name of ['unloaded_raise','unloaded_lower','loaded_raise','loaded_lower','claw_open','claw_close']){
   const a=items.get(name+'_start'),b=items.get(name+'_end');if(!a||!b)continue;const elapsed=(b.ms-a.ms)>>>0;
   if(elapsed>=0x80000000){issues.push({source:b.source,reason:'reversed/invalid timing interval'});continue;}
   timings.push({group,name,elapsed_ms:elapsed,source_start:a.source,source_end:b.source,observation:'human markers; not sensor-confirmed',qualified:false});
  }
  for(const c of items.values())if(c.name!=='free')recommendations.push({name:c.name,source:c.source,p16_degrees:c.lift,local_odom_x:c.x,local_odom_y:c.y,local_odom_heading:c.h,status:'UNQUALIFIED REVIEW CANDIDATE; not field target; never auto-applied'});
 }
 return {captures,issues,missing,pairs,timings,recommendations,legacy,stats};
}
function csv(rows,keys){return [keys.join(','),...rows.map(r=>keys.map(k=>{const x=r[k];const value=typeof x==='number'&&!Number.isFinite(x)?'':x??'';return '"'+String(value).replaceAll('"','""')+'"';}).join(','))].join('\r\n')+'\r\n';}
function writeAnalysis(input,out){
 if(fs.existsSync(out)&&fs.readdirSync(out).length)throw new Error('Output directory is not empty; preserve prior analysis');fs.mkdirSync(out,{recursive:true});
 const bytes=fs.readFileSync(input);fs.copyFileSync(input,path.join(out,'original-raw.log'));const result=analyze(bytes.toString('utf8'));
 for(const c of result.captures)Object.assign(c,Object.fromEntries(['p5_cdeg','p7_cdeg','p16_cdeg','imu_deg','rpm6','rpm4','rpm3','rpm2','raw_errors','rpm_errors'].map(k=>[k,c.detail?.[k]])));
 const hash=crypto.createHash('sha256').update(bytes).digest('hex');for(const c of [...result.captures,...result.recommendations])c.source_log_sha256=hash;
 fs.writeFileSync(path.join(out,'analysis.json'),JSON.stringify(result,null,2));
 for(const [file,rows,keys] of [
  ['waypoints.csv',result.captures,['source','source_log_sha256','name','ms','x','y','h','lift','claw_command','stationary','accepted','undone','raw_valid','usable','reason','p5_cdeg','p7_cdeg','p16_cdeg','imu_deg','rpm6','rpm4','rpm3','rpm2','raw_errors','rpm_errors']],
  ['named-measurements.csv',result.captures.filter(c=>c.name!=='free'),['source','name','ms','x','y','h','lift','usable','reason','p5_cdeg','p7_cdeg','p16_cdeg','imu_deg','rpm6','rpm4','rpm3','rpm2','raw_errors','rpm_errors']],
  ['lift-angles.csv',result.captures.filter(c=>/lift|clearance|preset/.test(c.name)),['source','name','lift','usable']],
  ['relative-pairs.csv',result.pairs,['group','from','to','source_from','source_to','forward','right','heading','positive_backoff','straight_diagnostic','qualified']],
  ['mechanism-timings.csv',result.timings,['group','name','elapsed_ms','source_start','source_end','observation','qualified']],
  ['review-candidates.csv',result.recommendations,['name','source','source_log_sha256','p16_degrees','local_odom_x','local_odom_y','local_odom_heading','status']],
  ['invalid-missing.csv',[...result.issues,...result.missing],['line','source','group','name','reason','optional']],
  ['legacy-results.csv',result.legacy,['type','session','trial','forward','right','dh','elapsed_ms','known_mm','reading_mm','error_mm','port','line']]])fs.writeFileSync(path.join(out,file),csv(rows,keys));
 fs.writeFileSync(path.join(out,'CALIBRATION_REPORT.md'),`# Calibration analysis\n\nRaw SHA-256: ${hash}\n\nCaptures: ${result.captures.length}; usable: ${result.captures.filter(c=>c.usable).length}; issues: ${result.issues.length}; missing guided measurements: ${result.missing.length}.\n\nRaw bytes are preserved in original-raw.log. Capture IDs include log session, trial and event ID. Raw details join by session, ID AND timestamp. Duplicate, undone, missing-detail and invalid readings are excluded from recommendations.\n\nAll review candidates remain UNQUALIFIED. Coordinates are local odometry observations, not surveyed field targets. Timings include human reaction and recorder scheduling; no mechanism completion sensor is inferred. Repair-affected lift heights, gaps and clearances require physical retesting. No robot configuration was written.\n\nSee relative-pairs.csv, mechanism-timings.csv, lift-angles.csv, review-candidates.csv and invalid-missing.csv. LOG_STATS evidence is preserved in analysis.json.\n`);
 const table=(rows,keys)=>rows.length?'| '+keys.join(' | ')+' |\n| '+keys.map(()=> '---').join(' | ')+' |\n'+rows.map(r=>'| '+keys.map(k=>String(r[k]??'').replaceAll('|','/')).join(' | ')+' |').join('\n'):'None recorded.';
 fs.appendFileSync(path.join(out,'CALIBRATION_REPORT.md'),'\n## Measurements (unqualified)\n\n'+table(result.recommendations,['name','source','p16_degrees','local_odom_x','local_odom_y','local_odom_heading'])+'\n\n## Relative observations (inches/degrees)\n\n'+table(result.pairs,['from','to','forward','right','heading'])+'\n\n## Human-marked timings\n\n'+table(result.timings,['name','elapsed_ms','source_start','source_end'])+'\n\n## Invalid or missing evidence\n\n'+table([...result.issues,...result.missing],['source','name','reason'])+'\n');
 return result;
}
module.exports={analyze,relative,writeAnalysis};
if(require.main===module){if(process.argv.length<4){console.error('Usage: node calibration_analysis.cjs INPUT_LOG NEW_OUTPUT_DIRECTORY');process.exitCode=1;}else{try{const r=writeAnalysis(path.resolve(process.argv[2]),path.resolve(process.argv[3]));console.log(`Analyzed ${r.captures.length} captures; ${r.issues.length} issues. Recommendations remain unqualified.`);}catch(e){console.error(e.message);process.exitCode=1;}}}
