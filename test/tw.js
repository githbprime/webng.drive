// drives assets/physics-worker.js inside a fake worker scope. node test/tw.js [wasm|js]
const vm=require('vm'),fs=require('fs'),path=require('path');const A=path.join(__dirname,'..','assets');const out=[];const mode=process.argv[2]||'wasm';
const sb={performance,setInterval:(f,ms)=>{sb._tick=f;},postMessage:(m)=>out.push(m),console,Float64Array,Float32Array,Int32Array,Uint8Array,Math,WebAssembly,Promise,String,Error,Object,Array,Number,TextDecoder,
 fetch:async u=>{const f=path.join(A,u);if(mode==='js'||!fs.existsSync(f))return{ok:false,status:404};const b=fs.readFileSync(f);return{ok:true,arrayBuffer:async()=>b.buffer.slice(b.byteOffset,b.byteOffset+b.byteLength)}}};
sb.self=sb;sb.importScripts=(...fs_)=>{for(const f of fs_)vm.runInContext(fs.readFileSync(path.join(A,f),'utf8'),sb)};
vm.createContext(sb);vm.runInContext(fs.readFileSync(path.join(A,'physics-worker.js'),'utf8'),sb);
const N=60,CS=6,HALF=N*CS/2,VV=N+1,pos=new Float32Array(VV*VV*3);for(let i=0;i<VV;i++)for(let j=0;j<VV;j++){const o=(i*VV+j)*3;pos[o]=-HALF+i*CS;pos[o+1]=0;pos[o+2]=-HALF+j*CS;}
const E={idle:850,stall:300,startRpm:240,redline:5600,inertia:.32,damping:.3,torqueScale:1,tq:[[0,.35],[500,.5],[900,.72],[1500,.9],[2500,1],[3500,.97],[4500,.85],[5600,.66]]};
const wait=ms=>new Promise(r=>setTimeout(r,ms));
(async()=>{
 const t0=Date.now();
 sb.onmessage({data:{t:'init',N,CS,HALF,pos,statics:[],jbeam:fs.readFileSync(path.join(A,'jbeam/b150.jbeam'),'utf8'),spawn:[0,.9],veh:{vars:{},mu:1,tq:430,awd:0,lock:0,eng:E}}});
 for(let i=0;i<200&&!out.some(o=>o.t==='ready');i++)await wait(50);
 const rd=out.find(o=>o.t==='ready');console.log('init ms',Date.now()-t0,'ready',rd&&JSON.stringify(rd),'errors',out.filter(o=>o.t==='err').map(o=>o.m).join('|')||'none');
 sb.onmessage({data:{t:'in',v:{live:1,gearSel:1,thr:1,thrA:0,steer:0},ts:1,paused:0}});
 const iv=setInterval(()=>sb._tick(),3);await wait(1500);clearInterval(iv);
 const snaps=out.filter(o=>o.t==='snap');const l=snaps[snaps.length-1];
 console.log('snaps',snaps.length,'last pos',l.p.map(v=>v.toFixed(2)).join(','),'rpm',l.rpm.toFixed(0),'gear',l.gear,'lu len',l.lu.length,'dmg max',Math.max(...l.dmg).toFixed(2));
 sb.onmessage({data:{t:'veh',veh:{vars:{lift:.17,tr:.44,track:.12,ballast:7},mu:.85,tq:520,awd:1,lock:2,eng:E}}});
 sb.onmessage({data:{t:'hz',hz:1500}});sb.onmessage({data:{t:'upright',dy:1}});sb.onmessage({data:{t:'release',groups:['hood']}});sb.onmessage({data:{t:'drag',i:5,x:0,y:2,z:0}});
 await wait(800);
 console.log('errors',out.filter(o=>o.t==='err').map(o=>o.m).join('|')||'none','| hzchg',JSON.stringify(out.filter(o=>o.t==='hzchg')),'| last snap nan',(()=>{const s=out.filter(o=>o.t==='snap').pop();return s.p.some(v=>!isFinite(v))})());
 process.exit(0);})();
