// drive the physics worker script inside a fake worker scope
const vm=require('vm'),fs=require('fs');const out=[];
const sb={performance,setInterval:(f,ms)=>{sb._tick=f;},postMessage:(m)=>out.push(m),console,Float64Array,Float32Array,Math};
sb.self=sb; sb.importScripts=(...fs_)=>{for(const f of fs_){vm.runInContext(fs.readFileSync('assets/'+f,'utf8'),sb);}};
vm.createContext(sb);vm.runInContext(fs.readFileSync('assets/physics-worker.js','utf8'),sb);
const N=60,CS=6,HALF=N*CS/2,VV=N+1,pos=new Float32Array(VV*VV*3);for(let i=0;i<VV;i++)for(let j=0;j<VV;j++){const o=(i*VV+j)*3;pos[o]=-HALF+i*CS;pos[o+1]=0;pos[o+2]=-HALF+j*CS;}
const E={idle:850,stall:300,startRpm:240,redline:5600,inertia:.32,damping:.3,torqueScale:1,tq:[[0,.35],[500,.5],[900,.72],[1500,.9],[2500,1],[3500,.97],[4500,.85],[5600,.66]]};
const t0=Date.now();
sb.onmessage({data:{t:'init',N,CS,HALF,pos,statics:[],jbeam:fs.readFileSync('assets/jbeam/b150.jbeam','utf8'),spawn:[0,.9],veh:{vars:{},mu:1,tq:430,awd:0,lock:0,eng:E}}});
console.log('init ms',Date.now()-t0,out.map(o=>o.t).join(','));
sb.onmessage({data:{t:'in',v:{live:1,gearSel:1,thr:1,thrA:0,steer:0},ts:1,paused:0}});
const wait=ms=>new Promise(r=>setTimeout(r,ms));
(async()=>{ // emulate a real-time loop: tick every 3 ms
 const iv=setInterval(()=>sb._tick(),3);await wait(1500);clearInterval(iv);
 const snaps=out.filter(o=>o.t==='snap');const l=snaps[snaps.length-1];
 console.log('snaps',snaps.length,'last pos',l.p.map(v=>v.toFixed(2)).join(','),'rpm',l.rpm.toFixed(0),'gear',l.gear,'lu len',l.lu.length,'dmg max',Math.max(...l.dmg).toFixed(2),'wh0',Array.from(l.wh.slice(0,9)).map(v=>v.toFixed(2)).join(' '));
 sb.onmessage({data:{t:'veh',veh:{vars:{lift:.17,tr:.44,track:.12,ballast:7},mu:.85,tq:520,awd:1,lock:2,eng:E}}});
 sb.onmessage({data:{t:'upright',dy:1}});sb.onmessage({data:{t:'release',groups:['hood']}});
 console.log('errors',out.filter(o=>o.t==='err').map(o=>o.m).join('|')||'none');
 process.exit(0);})();
