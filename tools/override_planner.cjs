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

function rectangle(o,name){
 requireThat(o&&typeof o==="object",name+" missing");const b={minX:num(o.minX,name+" minX"),maxX:num(o.maxX,name+" maxX"),minY:num(o.minY,name+" minY"),maxY:num(o.maxY,name+" maxY")};
 requireThat(b.minX<=b.maxX&&b.minY<=b.maxY,name+" inverted bounds");return b;
}
function rectangleCorners(b){return[{x:b.minX,y:b.minY},{x:b.maxX,y:b.minY},{x:b.maxX,y:b.maxY},{x:b.minX,y:b.maxY}];}
function resolveStep(step,g){
 requireThat(step&&typeof step.id==="string"&&/^[A-Za-z0-9_-]{1,48}$/.test(step.id),"Invalid waypoint ID");
 const h=heading(step.h),kind=step.kind;
 let q;
 if(kind==="red_dot"||kind==="center"){q=toC(step,kind==="red_dot"?"R":"C",g);}
 else if(kind==="collection_pin"){requireThat(step.lift_deg===0,"Collection geometry valid only at lowered zero");q={...sub(point(step,"pin"),rot(sub(g.pin,g.c),h)),h};}
 else if(kind==="held_pin"){const reach=point(step.pin_from_R,"measured elevated pin offset from R");requireThat(step.reach_measured===true&&num(step.lift_deg,"lift degrees")>=0,"Elevated reach requires measured profile");q={...sub(point(step,"held pin target"),rot(sub(reach,g.c),h)),h};}
 else if(kind==="goal_gap"){
  requireThat(step.gap_measured===true,"goal approach distances must be independently measured");
  const lateral=num(step.socket_x_from_R,"socket lateral X from R at score pose");
  let distance=step.front_edge_to_socket_in==null?null:num(step.front_edge_to_socket_in,"front edge to socket");
  if(step.base_gap_in!=null||step.base_edge_to_socket_in!=null){
   const gap=num(step.base_gap_in,"front chassis to goal base gap"),half=num(step.base_edge_to_socket_in,"goal base edge to socket along approach");requireThat(gap>=0&&half>0,"invalid measured goal gap/half-distance");
   if(distance!==null){const tolerance=num(step.consistency_tolerance_in,"measurement consistency tolerance");requireThat(tolerance>=0&&Math.abs(distance-gap-half)<=tolerance,"measured goal distances disagree");}
   else distance=gap+half;
  }
  requireThat(distance!==null&&distance>0,"front edge-to-socket distance required");
  const socketFromR={x:lateral,y:g.corners[0].y+distance};q={...sub(point(step,"goal socket center"),rot(sub(socketFromR,g.c),h)),h};
 }
 else throw new Error("Unknown target kind: "+kind);
 requireThat(step.reverse===undefined||typeof step.reverse==="boolean","reverse must be true or false");
 requireThat(step.profile===undefined||step.profile===null||["fast_transit","controlled_approach","precision","loaded"].includes(step.profile),"unknown motion profile");
 const envelope=step.envelope_r==null?null:rectangle(step.envelope_r,"measured robot-local envelope");
 if(envelope)requireThat(step.envelope_measured===true,"envelope requires actual measurement");
 return{...q,id:step.id,kind,reverse:step.reverse===true,profile:step.profile??null,source:step.source??"unspecified",envelope};
}

function localPose(c,start){return{...rot(sub(c,start),-start.h),h:heading(c.h-start.h)};}

function bodyPolygon(p,g){return g.corners.map(q=>add(p,rot(sub(q,g.c),p.h)));}
function envelopePolygon(p,g,b){return rectangleCorners(b).map(q=>add(p,rot(sub(q,g.c),p.h)));}

function bbox(poly){return{minX:Math.min(...poly.map(p=>p.x)),maxX:Math.max(...poly.map(p=>p.x)),minY:Math.min(...poly.map(p=>p.y)),maxY:Math.max(...poly.map(p=>p.y))};}

function overlap(a,b){return a.minX<=b.maxX&&a.maxX>=b.minX&&a.minY<=b.maxY&&a.maxY>=b.minY;}

function clearanceScreen(poses,g,f,obstacles,margin){
 num(margin,"screen margin");requireThat(margin>=0&&margin<=24,"screen margin must be in 0..24 in");
 requireThat(Array.isArray(obstacles)&&obstacles.length<=128,"invalid/too many obstacles");
 const bounds=obstacles.map(o=>{requireThat(typeof o.id==="string"&&o.id.trim(),"obstacle ID missing");return{...rectangle(o,"obstacle "+o.id),id:o.id};});
 requireThat(new Set(bounds.map(o=>o.id)).size===bounds.length,"duplicate obstacle ID");
 const findings=new Set(),unscreened=[];
 for(let j=0;j<poses.length;j++){
  let b=poses[j],a=j?poses[j-1]:b,dh=((b.h-a.h+540)%360)-180,n=Math.max(1,Math.ceil(Math.hypot(b.x-a.x,b.y-a.y)/0.5),Math.ceil(Math.abs(dh)/3));
  const envelopes=a.envelope&&b.envelope?[a.envelope,b.envelope]:null;
  if(!envelopes)unscreened.push(b.id+": missing measured mechanism/load envelope at one or both ends");
  for(let i=0;i<=n;i++){
   const t=i/n,p={x:a.x+(b.x-a.x)*t,y:a.y+(b.y-a.y)*t,h:a.h+dh*t};
   const poly=bodyPolygon(p,g);if(envelopes)for(const e of envelopes)poly.push(...envelopePolygon(p,g,e));
   const box=bbox(poly);box.minX-=margin;box.minY-=margin;box.maxX+=margin;box.maxY+=margin;
   const label=envelopes?"sampled chassis + measured endpoint envelopes":"sampled chassis only";
   if(box.minX<0||box.minY<0||box.maxX>f.w||box.maxY>f.l)findings.add(b.id+": "+label+" intersects perimeter");
   for(const o of bounds)if(overlap(box,o))findings.add(b.id+": "+label+" AABB overlaps "+o.id);
  }
 }
 return{findings:[...findings],unscreened,bounds};
}
function previewSVG(poses,g,f,bounds,status){
 const esc=x=>String(x).replace(/&/g,"&amp;").replace(/</g,"&lt;").replace(/>/g,"&gt;").replace(/"/g,"&quot;");
 const k=600/Math.max(f.w,f.l),X=x=>45+x*k,Y=y=>680-y*k;
 const poly=ps=>ps.map(p=>X(p.x).toFixed(2)+","+Y(p.y).toFixed(2)).join(" ");
 const lines=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 740 740" role="img" aria-label="Draft field route preview">','<rect width="740" height="740" fill="#fafafa"/>',`<text x="45" y="25" font-size="17" font-weight="bold">${esc(status)} — measured-frame route preview</text>`,'<text x="45" y="45" font-size="11">Illustrative straight connections, not verified swept paths or executable motions.</text>',`<rect x="${X(0)}" y="${Y(f.l)}" width="${f.w*k}" height="${f.l*k}" fill="#eef1f4" stroke="#26364a" stroke-width="2"/>`];
 for(const o of bounds){lines.push(`<rect x="${X(o.minX)}" y="${Y(o.maxY)}" width="${(o.maxX-o.minX)*k}" height="${(o.maxY-o.minY)*k}" fill="#e5a55e" fill-opacity=".42" stroke="#9b5322"/>`,`<text x="${X(o.minX)+2}" y="${Y(o.maxY)+12}" font-size="10">${esc(o.id)}</text>`);}
 lines.push(`<polyline points="${poly(poses)}" fill="none" stroke="#087c81" stroke-width="2.5" stroke-dasharray="5 3"/>`);
 for(const p of poses){const b=bodyPolygon(p,g);lines.push(`<polygon points="${poly([b[0],b[1],b[3],b[2]])}" fill="#2978a5" fill-opacity=".12" stroke="#2978a5"/>`);if(p.envelope)lines.push(`<polygon points="${poly(envelopePolygon(p,g,p.envelope))}" fill="none" stroke="#8137a4" stroke-dasharray="3 3"/>`);const ahead=add(p,rot({x:0,y:5},p.h));lines.push(`<line x1="${X(p.x)}" y1="${Y(p.y)}" x2="${X(ahead.x)}" y2="${Y(ahead.y)}" stroke="#0b344c" stroke-width="2"/>`,`<circle cx="${X(p.x)}" cy="${Y(p.y)}" r="3.5" fill="#0b344c"/>`,`<text x="${X(p.x)+5}" y="${Y(p.y)-5}" font-size="10">${esc(p.id)} ${p.h.toFixed(1)}°</text>`);}
 lines.push('<text x="45" y="706" font-size="11">O = inside bottom-left; +X right, +Y up; heading clockwise from +Y.</text>','<text x="45" y="722" font-size="11">Blue = chassis; purple = optional surveyed envelope; orange = obstacle bounds.</text>','</svg>');return lines.join("\n")+"\n";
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
 const matches=[...s.matchAll(/^#PATH\.JERRYIO-DATA (.+)$/gm)];requireThat(matches.length===1,"Exactly one editable JerryIO metadata record required; raw follow points cannot recover headings");
 const a=JSON.parse(matches[0][1]);requireThat(a.gc&&a.gc.coordinateSystem==="VEX Gaming Positioning System","Select VEX Gaming Positioning System before export");
 requireThat(typeof a.gc.fieldImage?.signature==="string"&&/^V5RC-Override-(H2H|Skills)-TopDownHighlighted-TileColor66_71$/.test(a.gc.fieldImage.signature),"Unexpected field image; use built-in V5RC Override match or Skills");
 const unit=num(a.gc.uol,"JerryIO length unit");requireThat([0.1,1,2.54,30.48,60.96,100].some(v=>Math.abs(v-unit)<1e-8),"unsupported JerryIO length unit");const u=unit/2.54;
 requireThat(Array.isArray(a.paths)&&a.paths.length>0&&a.paths.length<=128,"invalid path array");
 return a.paths.map(p=>{
  requireThat(typeof p.name==="string"&&Array.isArray(p.segments)&&p.segments.length>0&&p.segments.length<=128,"invalid path/segments");let previous=null;
  const segments=p.segments.map(seg=>{
   requireThat(Array.isArray(seg.controls)&&(seg.controls.length===2||seg.controls.length===4),"invalid segment control count");
   const controls=seg.controls.map((c,i)=>{const endpoint=i===0||i===seg.controls.length-1;requireThat(c?.__type===(endpoint?"end-point":"control"),"unexpected control type");const q=point(c,"control");return{x:q.x*u+f.w/2,y:q.y*u+f.l/2,...(endpoint?{h:heading(c.heading)}:{})};});
   if(previous)requireThat(Math.hypot(previous.x-controls[0].x,previous.y-controls[0].y)<.001&&Math.abs(((previous.h-controls[0].h+540)%360)-180)<.001,"discontinuous editor segments");
   previous=controls.at(-1);return{controls,curved:controls.length===4};
  });return{name:p.name,segments};
 });
}
function samples(row){
 requireThat(Array.isArray(row.raw_mm)&&row.raw_mm.length>=5&&row.raw_mm.length<=64,"record five to 64 raw readings in mm (invalid entries retained)");
 const valid=row.raw_mm.filter(x=>typeof x==="number"&&Number.isFinite(x)&&x>=20&&x<=2000).sort((a,b)=>a-b);
 const median=valid.length?(valid[Math.floor((valid.length-1)/2)]+valid[Math.floor(valid.length/2)])/2:null;
 return{sample_count:row.raw_mm.length,valid_count:valid.length,invalid_count:row.raw_mm.length-valid.length,median_mm:median,spread_mm:valid.length?valid.at(-1)-valid[0]:null};
}
function analyzeCalibration(row,g){
 requireThat(row.clear===true&&row.square_to_wall===true,"stationary optical beam must be observed clear and square to wall");
 const gap=num(row.ruler_in,"actual perpendicular optical face gap");requireThat(gap>0,"ruler gap must be positive");
 const z=samples(row),height=row.wall_height_in==null?null:num(row.wall_height_in,"actual wall height");
 const visible=height!==null&&height>g.p8.height&&height>0;
 return{suggested_in:row.suggested_in??null,ruler_gap_in:gap,...z,raw_bias_mm:z.median_mm===null?null:z.median_mm-gap*25.4,wall_height_in:height,beam_height_verified:visible,qualification:"DESCRIPTIVE ONLY; invalid samples and wall visibility must be reviewed",actuation_authorized:false};
}
function analyzeRange(row,g,f){
 requireThat(["left","right","near","far"].includes(row.wall),"wall must be left/right/near/far");requireThat(row.clear===true,"Wall visibility must be explicitly observed");
 const p=pose(row.red_dot,"sensor survey red dot"),m=g.p8,o=add(p,rot(m,p.h)),dir=rot({x:Math.sin(m.yaw*Math.PI/180)*Math.cos(m.pitch*Math.PI/180),y:Math.cos(m.yaw*Math.PI/180)*Math.cos(m.pitch*Math.PI/180)},p.h);
 requireThat(o.x>=0&&o.x<=f.w&&o.y>=0&&o.y<=f.l,"optical face outside measured field");
 const axis=["left","right"].includes(row.wall)?"x":"y",wall=row.wall==="left"||row.wall==="near"?0:axis==="x"?f.w:f.l;
 requireThat(Math.abs(dir[axis])>=Math.cos(15*Math.PI/180),"beam too oblique for this diagnostic");const expected=(wall-o[axis])/dir[axis];requireThat(expected>0,"beam faces away from wall");
 const hits=[{axis:"x",wall:0},{axis:"x",wall:f.w},{axis:"y",wall:0},{axis:"y",wall:f.l}].map(z=>Math.abs(dir[z.axis])>1e-9?(z.wall-o[z.axis])/dir[z.axis]:Infinity).filter(t=>Number.isFinite(t)&&t>=0).sort((a,b)=>a-b);
 requireThat(expected<=hits[0]+1e-6,"another field wall precedes selected wall");requireThat(hits.length<2||hits[1]-hits[0]>1e-6,"ambiguous corner hit");
 const wallHeight=num(row.wall_height_in,"actual wall height at beam");const beamHeight=m.height+expected*Math.sin(m.pitch*Math.PI/180);requireThat(beamHeight>0&&beamHeight<wallHeight,"beam not within actual wall height");
 requireThat(expected*25.4>=20&&expected*25.4<=2000,"expected range outside sensor specification");
 const z=samples(row);requireThat(z.valid_count>=5,"fewer than five valid samples; no correction proposal");
 const perp=num(row.ruler_in,"perpendicular optical face gap");requireThat(perp>0,"ruler gap must be positive");
 const spreadLimit=row.review_max_spread_mm==null?null:num(row.review_max_spread_mm,"review spread limit");requireThat(spreadLimit===null||spreadLimit>=0,"invalid review spread limit");
 const usable=z.invalid_count===0&&(spreadLimit===null||z.spread_mm<=spreadLimit),med=z.median_mm;
 return{wall:row.wall,axis,...z,raw_projected_gap_in:med/25.4*Math.abs(dir[axis]),ruler_gap_in:perp,projected_bias_in:med/25.4*Math.abs(dir[axis])-perp,survey_geometry_residual_in:Math.abs(wall-o[axis])-perp,diagnostic_red_dot_axis_from_range:usable?wall-rot(m,p.h)[axis]-med/25.4*dir[axis]:null,review_max_spread_mm:spreadLimit,qualification:"SHADOW ONLY; no qualified threshold, mount, frame or automatic correction is implied",actuation_authorized:false};
}
function rangeReview(d,g){
 const rows=d.p8_calibration??[],resets=d.p8_surveys??[];requireThat(Array.isArray(rows)&&rows.length<=64&&Array.isArray(resets)&&resets.length<=64,"invalid range survey arrays");
 let f=null,frameError=null;if(resets.length){try{f=field(d.field);}catch(e){frameError=e.message;}}
 const review=(a,fn)=>a.map((row,index)=>{try{return{index,...fn(row)};}catch(e){return{index,error:e.message,qualification:"NO PROPOSAL"};}});
 return{calibration:review(rows,r=>analyzeCalibration(r,g)),resets:review(resets,r=>{requireThat(f,frameError||"measured field dimensions required for reset candidate");return analyzeRange(r,g,f);}),actuation_authorized:false};
}

function prepare(d,g){
 const f=field(d.field);requireThat(d.status==="measured_draft"||d.status==="synthetic_test","status must explicitly identify measured draft or synthetic test");requireThat(["auto1","auto2","skills"].includes(d.route),"unknown route");requireThat(Array.isArray(d.waypoints)&&d.waypoints.length>=2&&d.waypoints.length<=128,"two to 128 waypoints required");
 if(d.status==="measured_draft")for(const w of d.waypoints)requireThat(typeof w.source==="string"&&w.source.trim()&&w.source!=="unspecified","label measured/planned source: "+w.id);
 const ps=d.waypoints.map(s=>resolveStep(s,g));requireThat(new Set(ps.map(p=>p.id)).size===ps.length,"duplicate waypoint IDs");requireThat(ps[0].kind==="red_dot"||ps[0].kind==="center","start must use surveyed R or C");
 for(const p of ps)requireThat(p.x>=0&&p.x<=f.w&&p.y>=0&&p.y<=f.l,"waypoint outside measured field: "+p.id);
 const screen=clearanceScreen(ps,g,f,d.obstacles??[],d.screen_margin_in??0),ranges=rangeReview(d,g);
 const draft=ps.map((p,i)=>{let q=localPose(p,ps[0]);return{id:p.id,field_C:{x:p.x,y:p.y,h:p.h},start_relative_C:q,reverse:p.reverse,profile:p.profile,source:p.source,envelope_r:p.envelope};});
 const cpp=["// REVIEW ONLY. Geometric C reference not qualified as runtime odom origin.","// Not a complete autonomous routine. Do not paste into live actuator code.","// Mechanism sequencing, stage clearance, stationarity and timeout gates are mandatory.","// Start-relative C coordinates assume the measured start heading as 0."];
 for(const [i,p] of draft.entries()){const q=p.start_relative_C;const f=x=>Number(x.toFixed(4));if(i===0){cpp.push("// setStartPose(0, 0, 0);");continue;}cpp.push("// "+p.id+" : moveToPose({"+f(q.x)+", "+f(q.y)+", "+f(q.h)+"}, TIMEOUT_MS, {.forwards="+(!p.reverse)+", .maxSpeed=REVIEWED_SPEED});");}
 const meta=pdjMeta(ps,f,g,d.route==="skills");if(d.status==="synthetic_test")meta.paths[0].name="SYNTHETIC TEST - DO NOT DEPLOY";
 return{meta,draft:{status:d.status,actuation_authorized:false,reference:"geometric C only; not established runtime odometry origin",screening:"sampled straight interpolation, conservative AABB; optional measured endpoint envelopes only; not actual Boomerang/swept path",findings:screen.findings,unscreened:screen.unscreened,waypoints:draft,p8:ranges},cpp:cpp.join("\n")+"\n",svg:previewSVG(ps,g,f,screen.bounds,d.status)};
}

function blank(){
 return{status:"measured_draft",route:"auto1",field:{units:"in",frame:"inside-bottom-left-clockwise-from-y",width:null,length:null},nominal_reference_only:{inside_metal:140.50,inside_portable:140.40,R1:[23.11,46.66],R2:[46.66,23.11],B1:[93.75,117.30],B2:[117.30,93.75],N1:[23.11,93.75],N2:[46.66,117.30],N3:[93.75,23.11],N4:[117.30,46.66],N0:[70.20,70.20]},screen_margin_in:0,waypoints:[{id:"start",kind:"red_dot",x:null,y:null,h:null,source:"survey"},{id:"preload_score",kind:"red_dot",x:null,y:null,h:null,source:"static scoring mockup"},{id:"retreat1",kind:"red_dot",x:null,y:null,h:null,reverse:true,source:"planned retreat, review clearance"},{id:"F1",kind:"collection_pin",x:null,y:null,h:null,lift_deg:0,source:"survey"},{id:"score1",kind:"red_dot",x:null,y:null,h:null,source:"static scoring mockup"},{id:"retreat2",kind:"red_dot",x:null,y:null,h:null,reverse:true,source:"planned retreat, review clearance"},{id:"F2",kind:"collection_pin",x:null,y:null,h:null,lift_deg:0,source:"survey"},{id:"score2",kind:"red_dot",x:null,y:null,h:null,source:"static scoring mockup"}],obstacles:[],p8_calibration:[],p8_surveys:[]};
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
 const goal={id:"goal",kind:"goal_gap",x:30,y:40,h:0,gap_measured:true,socket_x_from_R:3.75,base_gap_in:1,base_edge_to_socket_in:1.5};
 const q=resolveStep(goal,g);check(close(q.x,30.375)&&close(q.y,29.75),"measured goal gap target");
 const qr=resolveStep({...goal,h:90},g);check(close(qr.x,19.75)&&close(qr.y,39.625),"rotated goal gap target");
 check(rejects(()=>resolveStep({...goal,socket_x_from_R:null},g)),"reject missing goal lateral alignment");
 check(rejects(()=>resolveStep({...goal,front_edge_to_socket_in:4,consistency_tolerance_in:.125},g)),"reject inconsistent base/socket gap");
 check(rejects(()=>prepare(blank(),g)),"reject missing field");
 const d=blank();d.status="synthetic_test";d.field.width=140.5;d.field.length=140.5;d.waypoints=[{id:"start",kind:"red_dot",x:30,y:30,h:90},{id:"end",kind:"center",x:70,y:50,h:180}];d.obstacles=[{id:"test",minX:45,maxX:55,minY:35,maxY:55}];
 const a=prepare(d,g);check(a.draft.findings.length>0,"obstacle screen");check(a.draft.actuation_authorized===false,"no authorization");let i=importPDJ(pdjFile(a.meta),field(d.field));check(close(i[0].segments[0].controls[1].x,70)&&close(i[0].segments[0].controls[1].y,50)&&i[0].segments[0].controls[1].h===180,"metadata round trip");
 check(a.meta.gc.uol===2.54&&a.meta.paths[0].segments[0].controls[0].__type==="end-point","schema");
 check(close(a.meta.gc.robotWidth,14.25)&&close(a.meta.gc.robotHeight,15.5),"corrected symmetric longitudinal footprint");
 check(rejects(()=>importPDJ("1,2,3",field(d.field))),"reject raw follow data");
 const f=field(d.field),row={wall:"left",red_dot:{x:12.65,y:30,h:0},ruler_in:12,raw_mm:[304,305,305,306,305],clear:true,wall_height_in:11.5};
 const z=analyzeRange(row,g,f);check(z.axis==="x"&&close(z.survey_geometry_residual_in,0),"left P8 offset");check(Math.abs(z.diagnostic_red_dot_axis_from_range-12.65)<.02,"left reset estimate");
 check(rejects(()=>analyzeRange({...row,clear:false},g,f)),"reject blocked beam");
 check(rejects(()=>analyzeRange({...row,raw_mm:[9999,9999,305,306,305]},g,f)),"reject invalid samples");
 check(rejects(()=>analyzeRange({...row,wall:"right"},g,f)),"reject wrong-facing wall");
 check(rejects(()=>analyzeRange({...row,wall_height_in:10},g,f)),"reject beam above wall");
 check(analyzeRange({...row,raw_mm:[...row.raw_mm,9999]},g,f).diagnostic_red_dot_axis_from_range===null,"invalid sample blocks estimate");
 check(analyzeRange({...row,review_max_spread_mm:1},g,f).diagnostic_red_dot_axis_from_range===null,"spread threshold blocks estimate");
 check(rejects(()=>analyzeRange({...row,red_dot:{x:-3,y:30,h:0}},g,f)),"reject sensor outside field");
 const cal=analyzeCalibration({...row,square_to_wall:true},g);check(cal.beam_height_verified&&Math.abs(cal.raw_bias_mm-.2)<1e-8,"ruler-only calibration");
 check(analyzeCalibration({...row,square_to_wall:true,raw_mm:[9999,9999,9999,9999,9999]},g).median_mm===null,"retain invalid-only calibration");
 check(rangeReview({p8_calibration:[{...row,square_to_wall:true}],p8_surveys:[{}]},g).calibration[0].median_mm===305&&rangeReview({p8_surveys:[{}]},g).resets[0].error,"calibration without field pose despite incomplete reset");
 check(rejects(()=>prepare({...d,status:"measured_draft"},g)),"missing source rejected");
 check(rejects(()=>resolveStep({...d.waypoints[1],reverse:"false"},g)),"reject string reverse");
 check(rejects(()=>resolveStep({...d.waypoints[1],envelope_r:{minX:0,maxX:1,minY:0,maxY:1}},g)),"unmeasured envelope rejected");
 check(a.draft.unscreened.length===2&&a.svg.includes("<svg"),"report unscreened mechanisms and SVG");
 const edited=JSON.parse(JSON.stringify(a.meta));edited.paths[0].segments[0].controls.splice(1,0,{__type:"control",x:-1,y:2},{__type:"control",x:1,y:3});
 check(importPDJ(pdjFile(edited),f)[0].segments[0].curved,"preserve cubic controls");
 edited.gc.uol=99;check(rejects(()=>importPDJ(pdjFile(edited),f)),"reject unknown editor unit");
 edited.gc.uol=2.54;edited.gc.fieldImage.signature="wrong field";check(rejects(()=>importPDJ(pdjFile(edited),f)),"reject wrong field");
 return count;
}

if(require.main===module){
 const fs=require("node:fs"),path=require("node:path");
 try{
 const g=geomFromHeader(fs.readFileSync(path.join(__dirname,"..","include","robot_geometry.hpp"),"utf8"));
 const [cmd,input,out,fieldInput]=process.argv.slice(2);
 if(cmd==="self-test"){console.log("PASS: "+selfTest(g)+" checks");}
 else if(cmd==="template"){requireThat(input,"Specify output JSON filename");fs.writeFileSync(input,JSON.stringify(blank(),null,2)+"\n",{flag:"wx"});}
 else if(cmd==="plan"){requireThat(input&&out,"Specify survey JSON and new output directory");const d=JSON.parse(fs.readFileSync(input,"utf8"));const a=prepare(d,g);fs.mkdirSync(out,{recursive:false});fs.writeFileSync(path.join(out,d.status==="synthetic_test"?"SYNTHETIC_TEST.path.jerryio":"DRAFT.path.jerryio"),pdjFile(a.meta));fs.writeFileSync(path.join(out,"preview.svg"),a.svg);fs.writeFileSync(path.join(out,"review.json"),JSON.stringify(a.draft,null,2)+"\n");fs.writeFileSync(path.join(out,"commands.review.txt"),a.cpp);console.log("Draft only. Review clearance findings and confirm browser import; no robot upload.");}
 else if(cmd==="ranges"){requireThat(input&&out,"Specify range survey JSON and new report JSON");fs.writeFileSync(out,JSON.stringify(rangeReview(JSON.parse(fs.readFileSync(input,"utf8")),g),null,2)+"\n",{flag:"wx"});}
 else if(cmd==="import"){requireThat(input&&out&&fieldInput,"Specify exported JerryIO file, new output JSON and measured survey JSON");const f=field(JSON.parse(fs.readFileSync(fieldInput,"utf8")).field);fs.writeFileSync(out,JSON.stringify(importPDJ(fs.readFileSync(input,"utf8"),f),null,2)+"\n",{flag:"wx"});}
 else throw new Error("Usage: node tools/override_planner.cjs self-test | template <new.json> | plan <survey.json> <new-output-dir> | ranges <range-survey.json> <new-report.json> | import <editor-export> <new.json> <survey.json>");
 }catch(e){console.error(e.message);process.exitCode=1;}
}
module.exports={geomFromHeader,field,prepare,importPDJ,pdjFile,analyzeRange,analyzeCalibration,rangeReview,selfTest,blank,rot,pose,add,sub,heading};
