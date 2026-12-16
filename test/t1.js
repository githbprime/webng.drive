const JB=require('../assets/jbeam.js'), V=require('../assets/vehicle.js'), fs=require('fs');
const N=40,CS=6,HALF=N*CS/2,VV=N+1; const pos=new Float32Array(VV*VV*3);
for(let i=0;i<VV;i++)for(let j=0;j<VV;j++){const o=(i*VV+j)*3;pos[o]=-HALF+i*CS;pos[o+1]=0;pos[o+2]=-HALF+j*CS;}
const statics=[];
if(process.argv[2]==='wall'){const q=[0,0,0,1];statics.push({s:'box',a:[6,2,.5],p:[0,1.5,40],q,fr:.9});}
const world=new JB.World({N,CS,HALF,pos,statics});
const def=JB.load(fs.readFileSync('assets/jbeam/b150.jbeam','utf8')); const C=JB.compile(def,{});
const E={idle:850,stall:300,startRpm:240,redline:5600,inertia:.32,damping:.3,torqueScale:1,tq:[[0,.35],[400,.5],[900,.72],[1500,.9],[2500,1],[3500,.97],[4500,.85],[5600,.66]]};
const veh=new V.Vehicle(C,world,{eng:E,tq:430,awd:0,lock:0,mu:1});
veh.reset(0,0.9,0,0); const dt=1/960; let t=0;
function run(sec,f){const n=Math.round(sec*960);for(let i=0;i<n;i++){if(f)f(t);veh.step(dt);t+=dt;}}
const s=veh.soft; const rep=(l)=>{s.fit();const bad=s.x.some(v=>!isFinite(v));console.log(l.padEnd(10),'t',t.toFixed(2),'pos',s.pos.map(v=>v.toFixed(2)).join(','),'rpm',veh.engine.rpm.toFixed(0),'gear',veh.curG,'spd',(veh.spd*2.237).toFixed(1)+'mph','nan',bad,'broken',s.alive.reduce((a,b)=>a+(b?0:1),0));};
const t0=Date.now();
run(2.5); rep('settle'); 
const gy=s.x[veh.C.wheels[0].n1*3+1];console.log('hub y',gy.toFixed(3),'(design -0.40) body y',s.pos[1].toFixed(3),'wheel contact',veh.W.map(w=>w.contact+':'+(w.fz|0)).join(' '));
let mx=0;const d=new Float64Array(C.nn*3);s.localDisp(d);for(let i=0;i<d.length;i+=3)mx=Math.max(mx,Math.hypot(d[i],d[i+1],d[i+2]));console.log('max node disp after settle (m)',mx.toFixed(3));
if(process.argv[2]==='wall'){
 const IN=veh.IN; IN.live=1;IN.gearSel=1;IN.thr=1;IN.thrA=0;
 run(40,tt=>{ if(s.com[2]>34) IN.thr=0; });
 rep('wall'); console.log('front displacement max',(()=>{s.localDisp(d);let m=0;for(let i=0;i<d.length;i+=3)m=Math.max(m,Math.hypot(d[i],d[i+1],d[i+2]));return m.toFixed(2)})(),'hits',s.hits.length);
} else {
 const IN=veh.IN; IN.live=1;IN.gearSel=1;IN.thr=1;
 run(8,null); rep('accel8s'); 
 IN.steer=0.6; run(3,null); rep('steer+'); const q=s.q;const yaw=Math.atan2(2*(q[0]*q[2]+q[3]*q[1]),1-2*(q[0]*q[0]+q[1]*q[1]));console.log('yaw',yaw.toFixed(2),'(negative = right turn expected)');
 IN.steer=0;IN.thr=0;IN.brk=1; run(4,null); rep('brake');
}
console.log('cpu ms per sim second',((Date.now()-t0)/t).toFixed(0));
