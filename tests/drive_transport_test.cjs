const fs=require('fs'),assert=require('assert');
const root='_backup_drive_transport_20261126';
const before=fs.readFileSync(root+'/drive_diagnostics.cpp','utf8');
const after=fs.readFileSync('src/drive_diagnostics.cpp','utf8');
function formats(s){return Object.fromEntries([...s.matchAll(/line\("(EZ_DRIVE type=(\w+)[^"\n]*)"/g)].map(m=>[m[2],m[1].replace(/\\n/g,'\n')]));}
function render(f){return f.replace(/%([.](\d+))?([udf])/g,(_,p,n,t)=>t==='f'?(-600.125).toFixed(Number(n||0)):t==='u'?'100000':'1');}
function split(r){assert(r.length<2048);assert(/^[\x20-\x7e]*\n$/.test(r));const tokens=r.trim().split(' '),meta=t=>/^(type|port|seq|session|ms)=/.test(t);const prefix=['EZ_DRIVE',...tokens.filter(meta)].join(' ');let out=[],part=1,l=prefix+' part='+part;for(const t of tokens){if(t==='EZ_DRIVE'||meta(t))continue;assert(t.length+prefix.length+24<192);if(l.length+1+t.length+2>192){out.push(l+'\n');l=prefix+' part='+(++part);}l+=' '+t;}out.push(l+'\n');for(const x of out){assert(x.length<=191);assert(!x.includes('\0'));assert(/^[\x20-\x7e]*\n$/.test(x));for(const k of tokens.filter(meta))assert(x.includes(k));}const payload=x=>x.flatMap(l=>l.trim().split(' ').filter(t=>t!=='EZ_DRIVE'&&!meta(t)&&!/^part=/.test(t)));assert.deepEqual(payload(out),tokens.filter(t=>t!=='EZ_DRIVE'&&!meta(t)));return out;}
const old=formats(before),cur=formats(after);let oldFast=0,newFast=0,oldSlow=0,newSlow=0,longest=0,maxNew=0;
for(const type of Object.keys(cur)){const record=render(cur[type]);let lines=split(record);maxNew=Math.max(maxNew,...lines.map(l=>l.length));if(old[type])longest=Math.max(longest,render(old[type]).length);const mult=type==='MOTOR'||type==='HEALTH'?4:1;const size=lines.reduce((n,l)=>n+l.length,0)*mult;
 if(['INPUT','MOTOR','PERF'].includes(type)){oldFast+=render(old[type]).length*mult;newFast+=size;}
 if(['HEALTH','BATTERY'].includes(type)){oldSlow+=render(old[type]).length*mult;newSlow+=size;}
 split(record.replace(/-600\.\d+/g,'nan'));split(record.replace(/100000/g,'4294967295'));
}
console.log(JSON.stringify({oldFastBytes:oldFast,newFastBytes:newFast,oldSlowBytes:oldSlow,newSlowBytes:newSlow,oldBytesPerSecond:oldFast*10+oldSlow,newBytesPerSecond:newFast*5+newSlow,longestOldRecord:longest,maxNewRecord:maxNew}));
assert(after.includes('std::vsnprintf(record,sizeof(record),format,args)'));
assert(after.includes('static_cast<unsigned>(n)>=sizeof(record)'));
assert(after.includes('std::fwrite(output,1,length,stdout)'));
assert(!after.includes('sequence,pros::millis(),'));
console.log('PASS format-model: all schemas, token preservation, ASCII, NaN, max uint32 IDs, <=191 bytes and common timestamps. Model is not hardware transport validation.');
