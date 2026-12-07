const fs=require('fs'),crypto=require('crypto'),assert=require('assert'),path=require('path');
const base='work/modeprobe-followup';const hash=p=>crypto.createHash('sha256').update(fs.readFileSync(p)).digest('hex');
const results=[];
for(const file of fs.readdirSync(base+'/raw-logs')){
 const p=base+'/raw-logs/'+file,txt=fs.readFileSync(p,'utf8'),samples=[];
 for(const l of txt.split(/\r?\n/))if(l.startsWith('MODE_PROBE_NO_OUTPUT_V1 ')){const r={};for(const m of l.matchAll(/(\w+)=(\d+)/g))r[m[1]]=+m[2];samples.push(r);}
 const transitions=samples.filter((r,i)=>i===0||r.status!==samples[i-1].status);
 results.push({file,bytes:fs.statSync(p).size,sha256:hash(p),banner:(txt.match(/Version:.*Platform:.*/)||[])[0]||null,compiled:(txt.match(/Compiled:.*/)||[])[0]||null,samples:samples.length,last_ms:samples.at(-1)?.ms,transitions,autonomous_samples:samples.filter(r=>r.status&2).length,max_auton_callbacks:Math.max(0,...samples.map(r=>r.callbacks_auton)),decode_warnings:(txt.match(/Could not decode bytes/g)||[]).length,classification:samples.length?'Actual ModeProbe capture':'Filename says ModeProbe but contents are main-app telemetry; not independent-probe evidence'});
}
const probe=results.find(r=>r.file==='ModeProbe-20261205-060538.txt');assert(probe&&probe.samples>0);assert.deepStrictEqual(probe.transitions.map(r=>r.status),[0,5,0]);assert.strictEqual(probe.max_auton_callbacks,0);assert.strictEqual(probe.autonomous_samples,0);assert.strictEqual(probe.transitions[1].callbacks_compinit,1);assert.strictEqual(probe.transitions[2].callbacks_driver,2);
// Decision replay mirrors inspected 4.2.1 daemon ordering. This model does not measure a robot.
function dispatch(old,s){if((s&1)&&(old&1))return 'unchanged';if(((s^old)&4)&&((s&5)===5))return 'competition_initialize';if(s&1)return 'disabled';if(s&2)return 'autonomous';return 'opcontrol';}
assert.strictEqual(dispatch(0,5),'competition_initialize');assert.strictEqual(dispatch(5,0),'opcontrol');for(const s of [2,6,14])assert.strictEqual(dispatch(5,s),'autonomous');assert.notStrictEqual(dispatch(0,5),'autonomous');
const expected=JSON.parse(fs.readFileSync('work/autonomous-regression/competition-build/manifest.json'));
for(const r of expected.source)assert.strictEqual(hash(r.file).toUpperCase(),r.sha256.toUpperCase(),'Protected compiled source changed: '+r.file);
for(const r of expected.binaries){assert.strictEqual(hash('work/autonomous-regression/competition-build/'+r.file).toUpperCase(),r.sha256.toUpperCase());assert.strictEqual(hash('bin/'+r.file).toUpperCase(),r.sha256.toUpperCase(),'Root bin no longer matches supplied competition build');}
const summary={captured_logs:results,decision_replay:'PASS 0->5 compinit;5->0 driver; genuine autonomous statuses2/6/14 select autonomous',compiled_sources_verified:expected.source.length,saved_and_root_binaries_verified:expected.binaries.length,robot_source_changes_this_followup:0,uploads:0,limitations:['20ms observer sampling does not exclude sub-sample pulses; kernel callback count also remains zero.','Available physical capture ends at8667ms, not the15167ms in the user narrative.','competition connected bit is not controller radio link connectivity.']};
fs.writeFileSync('docs/modeprobe-followup/LOG_ANALYSIS.json',JSON.stringify(summary,null,2));
const inventory=[];for(const d of ['src','include','firmware']){const walk=p=>{for(const e of fs.readdirSync(p,{withFileTypes:true})){const q=path.join(p,e.name);if(e.isDirectory())walk(q);else inventory.push({file:q,sha256:hash(q)});}};walk(d);}for(const p of ['Makefile','common.mk','project.pros','work/autonomous-regression/mode-probe/src/main.cpp'])inventory.push({file:p,sha256:hash(p)});
fs.writeFileSync('docs/modeprobe-followup/PROTECTED_SOURCE_HASHES.json',JSON.stringify(inventory,null,2));
console.log(JSON.stringify({logs:results.map(r=>({file:r.file,samples:r.samples,last_ms:r.last_ms,transitions:r.transitions.map(t=>({ms:t.ms,status:t.status}))})),compiled_sources_verified:expected.source.length,decision_replay:'PASS',root_binary_match:'PASS'},null,2));
