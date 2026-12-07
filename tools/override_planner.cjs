"use strict";
// Offline planning only. No PROS imports, actuator writes, or firmware generation.
function requireThat(ok,msg){if(!ok)throw new Error(msg);}

function num(x,name){requireThat(typeof x==="number"&&Number.isFinite(x),name+" must be a finite number; no missing or nominal substitutions");return x;}

function heading(h){return ((num(h,"heading")%360)+360)%360;}

function point(p,name){requireThat(p&&typeof p==="object",name+" is missing");return {x:num(p.x,name+".x"),y:num(p.y,name+".y")};}

function pose(p,name){return {...point(p,name),h:heading(p.h)};}

function rot(p,h){const r=heading(h)*Math.PI/180;return{x:p.x*Math.cos(r)+p.y*Math.sin(r),y:-p.x*Math.sin(r)+p.y*Math.cos(r)};}

function add(a,b){return{x:a.x+b.x,y:a.y+b.y};}

function sub(a,b){return{x:a.x-b.x,y:a.y-b.y};}

function geomFromHeader(s){
 function p(name){const m=s.match(new RegExp("\\b"+name+"\\s*\\{\\s*([-+.\\d]+)\\s*,\\s*([-+.\\d]+)\\s*\\}"));requireThat(m,"Missing geometry "+name);return{x:Number(m[1]),y:Number(m[2])};}
 const c=p("center_from_red_dot"),pin=p("collection_pin_r"),m=s.match(/left_sensor\s*\{\s*\{\s*([-+.\d]+)\s*,\s*([-+.\d]+)\s*\}\s*,\s*([-+.\d]+)\s*,\s*([-+.\d]+)\s*,\s*([-+.\d]+)\s*\}/);
 requireThat(m,"Missing P8 mount");const corners=s.match(/chassis_corners_r\s*\{\{([\s\S]*?)\}\};/);
 requireThat(corners,"Missing chassis corners");let pts=[...corners[1].matchAll(/\{\s*([-+.\d]+)\s*,\s*([-+.\d]+)\s*\}/g)].map(a=>({x:Number(a[1]),y:Number(a[2])}));requireThat(pts.length===4,"Expected four corners");
 return{c,pin,corners:pts,p8:{x:Number(m[1]),y:Number(m[2]),height:Number(m[3]),yaw:Number(m[4]),pitch:Number(m[5])}};
}

function field(d){requireThat(d&&d.units==="in"&&d.frame==="inside-bottom-left-clockwise-from-y","Explicit field frame and inches required");let w=num(d.width,"actual field width"),l=num(d.length,"actual field length");requireThat(w>100&&w<160&&l>100&&l<160,"Check measured field dimensions");return{w,l};}

function toC(p,ref,g){const q=pose(p,"target pose");requireThat(ref==="R"||ref==="C","pose reference must be R or C");return{...((ref==="R")?add(q,rot(g.c,q.h)):point(q,"C")) ,h:q.h};}

function resolveStep(step,g){
 requireThat(step&&typeof step.id==="string"&&/^[A-Za-z0-9_-]{1,48}$/.test(step.id),"Invalid waypoint ID");
 const h=heading(step.h),kind=step.kind;
 let q;
 if(kind==="red_dot"||kind==="center"){q=toC(step,kind==="red_dot"?"R":"C",g);}
 else if(kind==="collection_pin"){requireThat(step.lift_deg===0,"Collection geometry valid only at lowered zero");q={...sub(point(step,"pin"),rot(sub(g.pin,g.c),h)),h};}
 else if(kind==="held_pin"){const reach=point(step.pin_from_R,"measured elevated pin offset from R");requireThat(step.reach_measured===true&&num(step.lift_deg,"lift degrees")>=0,"Elevated reach requires measured profile");q={...sub(point(step,"held pin target"),rot(sub(reach,g.c),h)),h};}
 else throw new Error("Unknown target kind: "+kind);
 return{...q,id:step.id,kind,reverse:step.reverse===true,profile:step.profile??null,source:step.source??"unspecified"};
}

function localPose(c,start){return{...rot(sub(c,start),-start.h),h:heading(c.h-start.h)};}

function bodyPolygon(p,g){return g.corners.map(q=>add(p,rot(sub(q,g.c),p.h)));}

function bbox(poly){return{minX:Math.min(...poly.map(p=>p.x)),maxX:Math.max(...poly.map(p=>p.x)),minY:Math.min(...poly.map(p=>p.y)),maxY:Math.max(...poly.map(p=>p.y))};}

function overlap(a,b){return a.minX<=b.maxX&&a.maxX>=b.minX&&a.minY<=b.maxY&&a.maxY>=b.minY;}

function clearanceScreen(poses,g,f,obstacles,margin){
 num(margin,"screen margin");requireThat(margin>=0,"margin must be nonnegative");const bounds=(obstacles??[]).map(o=>{let b={id:String(o.id),minX:num(o.minX,"obstacle minX"),maxX:num(o.maxX,"obstacle maxX"),minY:num(o.minY,"obstacle minY"),maxY:num(o.maxY,"obstacle maxY")};requireThat(b.minX<=b.maxX&&b.minY<=b.maxY,"inverted obstacle bounds");return b;});
 const findings=new Set();
 for(let j=0;j<poses.length;j++){let b=poses[j],a=j?poses[j-1]:b,dh=((b.h-a.h+540)%360)-180;let n=Math.max(1,Math.ceil(Math.hypot(b.x-a.x,b.y-a.y)/0.5),Math.ceil(Math.abs(dh)/3));
 for(let i=0;i<=n;i++){const t=i/n,p={x:a.x+(b.x-a.x)*t,y:a.y+(b.y-a.y)*t,h:a.h+dh*t};const box=bbox(bodyPolygon(p,g));box.minX-=margin;box.minY-=margin;box.maxX+=margin;box.maxY+=margin;
 if(box.minX<0||box.minY<0||box.maxX>f.w||box.maxY>f.l)findings.add(b.id+": chassis screening envelope intersects perimeter");
 for(const o of bounds)if(overlap(box,o))findings.add(b.id+": conservative chassis AABB overlaps "+o.id);
 }}
 return [...findings];
}

function pdjMeta(poses,f,g,skills){
 let next=0,uid=()=>("Valkyrie"+String(++next).padStart(7,"0"));const pts=poses.map(p=>({__type:"end-point",uid:uid(),lock:false,visible:true,x:p.x-f.w/2,y:p.y-f.l/2,heading:p.h}));
 const segments=pts.slice(1).map((p,i)=>({uid:uid(),controls:[pts[i],p],speedProfiles:[],lookaheadKeyframes:[]}));
 const range=(max,step,from,to)=>({minLimit:{value:0,label:"0"},maxLimit:{value:max,label:String(max)},step,from,to});
 const suffix=skills?"Skills":"H2H";
 const xs=g.corners.map(p=>p.x-g.c.x),ys=g.corners.map(p=>p.y-g.c.y);
 return{appVersion:"0.11.0",format:"path.jerryio v0.1",gc:{robotWidth:2*Math.max(...xs.map(Math.abs)),robotHeight:2*Math.max(...ys.map(Math.abs)),robotIsHolonomic:false,showRobot:true,uol:2.54,pointDensity:0.8,controlMagnetDistance:2,coordinateSystem:"VEX Gaming Positioning System",fieldImage:{displayName:"V5RC 2027 - Override"+(skills?" (Skills)":""),signature:"V5RC-Override-"+suffix+"-TopDownHighlighted-TileColor66_71",origin:{__type:"built-in"}}},paths:[{name:"DRAFT - physical field targets",uid:uid(),lock:false,visible:true,segments,pc:{speedLimit:range(600,1,40,120),bentRateApplicableRange:range(1,.001,0,.1)}}]};
}

function pdjFile(meta){
 const lines=["#PATH-POINTS-START DRAFT - visualization only, not a LemLib follow asset"];
 const segs=meta.paths[0].segments;
 if(segs.length){const a=segs[0].controls[0];lines.push([a.x*2.54,a.y*2.54,0,a.heading].join(","));}
 for(const s of segs){const b=s.controls[s.controls.length-1];lines.push([b.x*2.54,b.y*2.54,0,b.heading].join(","));}
 return lines.join("\n")+"\n#PATH.JERRYIO-DATA "+JSON.stringify(meta)+"\n";
}

function importPDJ(s,f){
 const m=s.match(/^#PATH\.JERRYIO-DATA (.+)$/m);requireThat(m,"No editable JerryIO metadata; raw follow points cannot recover headings");const a=JSON.parse(m[1]);requireThat(a.gc&&a.gc.coordinateSystem==="VEX Gaming Positioning System","Select VEX Gaming Positioning System before export");const u=num(a.gc.uol,"JerryIO length unit")/2.54;requireThat(u>0,"bad unit");
 return a.paths.map(p=>({name:p.name,segments:p.segments.map(s=>({controls:s.controls.map(c=>({...point(c,"control"),x:c.x*u+f.w/2,y:c.y*u+f.l/2,...(c.__type==="end-point"?{h:heading(c.heading)}:{})})),curved:s.controls.length===4}))}));
}

function analyzeRange(row,g,f){
 requireThat(row.wall==="left"||row.wall==="right"||row.wall==="near"||row.wall==="far","wall must be left/right/near/far");requireThat(row.clear===true,"Wall visibility must be explicitly observed");
 const p=pose(row.red_dot,"sensor survey red dot"),m=g.p8,o=add(p,rot(m,p.h)),dir=rot({x:Math.sin(m.yaw*Math.PI/180)*Math.cos(m.pitch*Math.PI/180),y:Math.cos(m.yaw*Math.PI/180)*Math.cos(m.pitch*Math.PI/180)},p.h);
 const axis=["left","right"].includes(row.wall)?"x":"y",wall=row.wall==="left"||row.wall==="near"?0:axis==="x"?f.w:f.l;
 requireThat(Math.abs(dir[axis])>=Math.cos(15*Math.PI/180),"beam too oblique for this diagnostic");const expected=(wall-o[axis])/dir[axis];requireThat(expected>0,"beam faces away from wall");
 const hits=[{axis:"x",wall:0},{axis:"x",wall:f.w},{axis:"y",wall:0},{axis:"y",wall:f.l}].map(z=>Math.abs(dir[z.axis])>1e-9?(z.wall-o[z.axis])/dir[z.axis]:Infinity).filter(t=>t>=0);
 requireThat(expected<=Math.min(...hits)+1e-6,"another field wall precedes selected wall");
 requireThat(Array.isArray(row.raw_mm)&&row.raw_mm.length>=5,"record five raw readings in mm");
 const valid=row.raw_mm.filter(x=>typeof x==="number"&&Number.isFinite(x)&&x>=20&&x<=2000).sort((a,b)=>a-b);requireThat(valid.length>=5,"fewer than five valid samples; no correction proposal");
 const med=(valid[Math.floor((valid.length-1)/2)]+valid[Math.floor(valid.length/2)])/2,perp=num(row.ruler_in,"perpendicular optical face gap");requireThat(perp>0,"ruler gap must be positive");
 const predictedPerp=Math.abs(wall-o[axis]);return{wall:row.wall,axis,median_mm:med,spread_mm:valid.at(-1)-valid[0],invalid_count:row.raw_mm.length-valid.length,raw_projected_gap_in:med/25.4*Math.abs(dir[axis]),ruler_gap_in:perp,projected_bias_in:med/25.4*Math.abs(dir[axis])-perp,survey_geometry_residual_in:predictedPerp-perp,diagnostic_red_dot_axis_from_range:wall-rot(m,p.h)[axis]-med/25.4*dir[axis],qualification:"SHADOW ONLY; never apply automatically"};
}

function prepare(d,g){
 const f=field(d.field);requireThat(d.status==="measured_draft"||d.status==="synthetic_test","status must explicitly identify measured draft or synthetic test");requireThat(Array.isArray(d.waypoints)&&d.waypoints.length>=2,"at least start and one target required");
 const ps=d.waypoints.map(s=>resolveStep(s,g));requireThat(new Set(ps.map(p=>p.id)).size===ps.length,"duplicate waypoint IDs");requireThat(ps[0].kind==="red_dot"||ps[0].kind==="center","start must use surveyed R or C");
 for(const p of ps)requireThat(p.x>=0&&p.x<=f.w&&p.y>=0&&p.y<=f.l,"waypoint outside measured field: "+p.id);
 const findings=clearanceScreen(ps,g,f,d.obstacles??[],d.screen_margin_in??0);
 const ranges=(d.p8_surveys??[]).map(row=>{try{return analyzeRange(row,g,f);}catch(e){return{error:e.message,qualification:"NO PROPOSAL"};}});
 const draft=ps.map((p,i)=>{let q=localPose(p,ps[0]);return{id:p.id,field_C:{x:p.x,y:p.y,h:p.h},start_relative_C:q,reverse:p.reverse,profile:p.profile};});
 const cpp=["// REVIEW ONLY. Geometric C reference not qualified as runtime odom origin.","// Not a complete autonomous routine. Do not paste into live actuator code.","// Mechanism sequencing, stage clearance, stationarity and timeout gates are mandatory.","// Start-relative C coordinates assume the measured start heading as 0."];
 for(const [i,p] of draft.entries()){const q=p.start_relative_C;const f=x=>Number(x.toFixed(4));if(i===0){cpp.push("// setStartPose(0, 0, 0);");continue;}cpp.push("// "+p.id+" : moveToPose({"+f(q.x)+", "+f(q.y)+", "+f(q.h)+"}, TIMEOUT_MS, {.forwards="+(!p.reverse)+", .maxSpeed=REVIEWED_SPEED});");}
 return{meta:pdjMeta(ps,f,g,d.route==="skills"),draft:{status:d.status,actuation_authorized:false,reference:"geometric C only; not established runtime odometry origin",screening:"sampled chassis only, conservative AABB; excludes claw/load/actual boomerang and true swept path",findings,waypoints:draft,p8:ranges},cpp:cpp.join("\n")+"\n"};
}

function blank(){
 return{status:"measured_draft",route:"auto1",field:{units:"in",frame:"inside-bottom-left-clockwise-from-y",width:null,length:null},nominal_reference_only:{inside_metal:140.50,inside_portable:140.40,R1:[23.11,46.66],R2:[46.66,23.11],B1:[93.75,117.30],B2:[117.30,93.75],N0:[70.20,70.20]},screen_margin_in:0,waypoints:[{id:"start",kind:"red_dot",x:null,y:null,h:null,source:"survey"},{id:"preload_score",kind:"red_dot",x:null,y:null,h:null,source:"static scoring mockup"},{id:"retreat1",kind:"red_dot",x:null,y:null,h:null,reverse:true},{id:"F1",kind:"collection_pin",x:null,y:null,h:null,lift_deg:0},{id:"score1",kind:"red_dot",x:null,y:null,h:null},{id:"retreat2",kind:"red_dot",x:null,y:null,h:null,reverse:true},{id:"F2",kind:"collection_pin",x:null,y:null,h:null,lift_deg:0},{id:"score2",kind:"red_dot",x:null,y:null,h:null}],obstacles:[],p8_surveys:[]};
}

function selfTest(g){
 let count=0;function check(v,s){requireThat(v,"TEST FAIL: "+s);count++;}function close(a,b){return Math.abs(a-b)<1e-8;}function rejects(fn){try{fn();return false;}catch{return true;}}
 check(close(g.c.x,4.125)&&close(g.c.y,1.25),"measured C");
 check(close(rot({x:0,y:1},90).x,1),"CW heading");
 check(close(rot({x:1,y:0},90).y,-1),"CW right axis");
 for(let h of [0,90,180,270,359]){let p=toC({x:30,y:40,h},"R",g);let q=sub(p,rot(g.c,h));check(close(q.x,30)&&close(q.y,40),"R/C inverse "+h);}
 const p=resolveStep({id:"pin",kind:"collection_pin",x:30,y:40,h:0,lift_deg:0},g);
 check(close(p.x,30.375)&&close(p.y,31.125),"collection target");
 check(rejects(()=>resolveStep({id:"pin",kind:"collection_pin",x:30,y:40,h:0,lift_deg:100},g)),"reject high lift");
 check(rejects(()=>prepare(blank(),g)),"reject missing field");
 const d=blank();d.status="synthetic_test";d.field.width=140.5;d.field.length=140.5;d.waypoints=[{id:"start",kind:"red_dot",x:30,y:30,h:90},{id:"end",kind:"center",x:70,y:50,h:180}];d.obstacles=[{id:"test",minX:45,maxX:55,minY:35,maxY:55}];
 const a=prepare(d,g);check(a.draft.findings.length>0,"obstacle screen");check(a.draft.actuation_authorized===false,"no authorization");let i=importPDJ(pdjFile(a.meta),field(d.field));check(close(i[0].segments[0].controls[1].x,70)&&close(i[0].segments[0].controls[1].y,50)&&i[0].segments[0].controls[1].h===180,"metadata round trip");
 check(a.meta.gc.uol===2.54&&a.meta.paths[0].segments[0].controls[0].__type==="end-point","schema");
 check(rejects(()=>importPDJ("1,2,3",field(d.field))),"reject raw follow data");
 const f=field(d.field),row={wall:"left",red_dot:{x:12.65,y:30,h:0},ruler_in:12,raw_mm:[304,305,305,306,305],clear:true};
 const z=analyzeRange(row,g,f);check(z.axis==="x"&&close(z.survey_geometry_residual_in,0),"left P8 offset");check(Math.abs(z.diagnostic_red_dot_axis_from_range-12.65)<.02,"left reset estimate");
 check(rejects(()=>analyzeRange({...row,clear:false},g,f)),"reject blocked beam");
 check(rejects(()=>analyzeRange({...row,raw_mm:[9999,9999,305,306,305]},g,f)),"reject invalid samples");
 check(rejects(()=>analyzeRange({...row,wall:"right"},g,f)),"reject wrong-facing wall");
 return count;
}

if(require.main===module){
 const fs=require("node:fs"),path=require("node:path");
 try{
 const g=geomFromHeader(fs.readFileSync(path.join(__dirname,"..","include","robot_geometry.hpp"),"utf8"));
 const [cmd,input,out,fieldInput]=process.argv.slice(2);
 if(cmd==="self-test"){console.log("PASS: "+selfTest(g)+" checks");}
 else if(cmd==="template"){requireThat(input,"Specify output JSON filename");fs.writeFileSync(input,JSON.stringify(blank(),null,2)+"\n",{flag:"wx"});}
 else if(cmd==="plan"){requireThat(input&&out,"Specify survey JSON and new output directory");const d=JSON.parse(fs.readFileSync(input,"utf8"));const a=prepare(d,g);fs.mkdirSync(out,{recursive:false});fs.writeFileSync(path.join(out,"DRAFT.path.jerryio"),pdjFile(a.meta));fs.writeFileSync(path.join(out,"review.json"),JSON.stringify(a.draft,null,2)+"\n");fs.writeFileSync(path.join(out,"commands.review.txt"),a.cpp);console.log("Draft only. Review clearance findings and confirm browser import; no robot upload.");}
 else if(cmd==="import"){requireThat(input&&out&&fieldInput,"Specify exported JerryIO file, new output JSON and measured survey JSON");const f=field(JSON.parse(fs.readFileSync(fieldInput,"utf8")).field);fs.writeFileSync(out,JSON.stringify(importPDJ(fs.readFileSync(input,"utf8"),f),null,2)+"\n",{flag:"wx"});}
 else throw new Error("Usage: node tools/override_planner.cjs self-test | template <new.json> | plan <survey.json> <new-output-dir> | import <editor-export> <new.json> <survey.json>");
 }catch(e){console.error(e.message);process.exitCode=1;}
}
module.exports={geomFromHeader,field,prepare,importPDJ,pdjFile,analyzeRange,selfTest,blank};
