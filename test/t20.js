// 2000 Hz: JS vs WASM solver, self collision on/off. usage: node test/t20.js [wall|drop|free] [hz]
const JB=require('../assets/jbeam.js');require('../assets/jbeam-ext.js');const V=require('../assets/vehicle.js'),fs=require('fs');
const kind=process.argv[2]||'wall',HZ=+(process.argv[3]||2000),dt=1/HZ;
const N=60,CS=6,HALF=N*CS/2,VV=N+1;const pos=new Float32Array(VV*VV*3);
for(let i=0;i<VV;i++)for(let j=0;j<VV;j++){const o=(i*VV+j)*3;pos[o]=-HALF+i*CS;pos[o+1]=0;pos[o+2]=-HALF+j*CS;}
const q=[0,0,0,1],statics=kind==='wall'?[{s:'box',a:[6,2,.5],p:[0,1.5,40],q,fr:.9}]:[];
const def=JB.load(fs.readFileSync(__dirname+'/../assets/jbeam/b150.jbeam','utf8'));
const E={idle:850,stall:300,startRpm:240,redline:5600,inertia:.32,damping:.3,torqueScale:1,tq:[[0,.35],[500,.5],[900,.72],[1500,.9],[2500,1],[3500,.97],[4500,.85],[5600,.66]]};
function run(label,wasm,self){
  JB.forceJS=!wasm;const world=new JB.World({N,CS,HALF,pos,statics});const C=JB.compile(def,{},{dt});
  const veh=new V.Vehicle(C,world,{eng:E,tq:430,mu:1});const s=veh.soft;s.selfOn=self;veh.reset(0,.9,kind==='wall'?20:0,0);
  const t0=Date.now();for(let i=0;i<HZ*1.5;i++)veh.step(dt);
  const spd=kind==='wall'?14:0;if(kind==='wall'){for(let i=0;i<C.nn;i++)s.v[i*3+2]=spd;veh.W.forEach(w=>w.om=spd/.385);}
  const secs=kind==='wall'?3:2;if(kind==='drop'){veh.reset(0,2.2,0,0);}
  let mind=1e9;for(let i=0;i<HZ*secs;i++){veh.step(dt);}
  const ms=Date.now()-t0;s.fit();const nanv=s.x.some(v=>!isFinite(v));
  // penetrations: non-excluded node/triangle pairs closer than half the thickness
  const tri=new Float64Array(9),qq=new Float64Array(3),ww=new Float64Array(3);let pen=0,worst=1e9;
  for(let t=0;t<C.nt;t++){for(let k=0;k<9;k++)tri[k]=s.x[[C.ta,C.tb,C.tc][(k/3)|0][t]*3+k%3];
   for(let i=0;i<C.nn;i++){if(C.sex[i*C.nt+t])continue;const d=Math.sqrt(JB.closestTri(s.x[i*3],s.x[i*3+1],s.x[i*3+2],tri,qq,ww));if(d<.02)pen++;worst=Math.min(worst,d);}}
  let br=0,pl=0;for(let b=0;b<C.nb;b++){if(!s.alive[b])br++;else if(Math.abs(s.l0[b]-C.bl0[b])>.02*C.bl0[b])pl++;}
  const d=new Float64Array(C.nn*3);s.localDisp(d);let mx=0,who='';for(let i=0;i<C.nn;i++){const m=Math.hypot(d[i*3],d[i*3+1],d[i*3+2]);if(m>mx){mx=m;who=C.names[i]}}
  console.log(label.padEnd(12),'cpu ms/sim-s',(ms/(1.5+secs)).toFixed(0),'| nan',nanv,'| broken',br,'plastic',pl,'| max disp',mx.toFixed(2),who,'| self-pen pairs',pen,'min dist',worst.toFixed(3),'| y',s.pos[1].toFixed(2),'z',s.pos[2].toFixed(1));
}
console.log(kind,HZ,'Hz');
run('JS  self off',false,false);run('JS  self on',false,true);
if(fs.existsSync(__dirname+'/../assets/physics.wasm')){JB.initWasm(fs.readFileSync(__dirname+'/../assets/physics.wasm')).then(ok=>{console.log('wasm loaded',ok,JB.wasmError||'');if(!ok)return;run('WASM self off',true,false);run('WASM self on',true,true)})}
