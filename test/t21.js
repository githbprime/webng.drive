// drive test: accel, steer, brake at a given rate, JS or wasm. node test/t21.js [hz] [js|wasm]
const JB=require('../assets/jbeam.js');require('../assets/jbeam-ext.js');const V=require('../assets/vehicle.js'),fs=require('fs');
const HZ=+(process.argv[2]||2000),mode=process.argv[3]||'wasm',dt=1/HZ,SELF=process.argv[4]!=='noself';
const N=60,CS=6,HALF=N*CS/2,VV=N+1;const pos=new Float32Array(VV*VV*3);
for(let i=0;i<VV;i++)for(let j=0;j<VV;j++){const o=(i*VV+j)*3;pos[o]=-HALF+i*CS;pos[o+1]=0;pos[o+2]=-HALF+j*CS;}
const E={idle:850,stall:300,startRpm:240,redline:5600,inertia:.32,damping:.3,torqueScale:1,tq:[[0,.35],[500,.5],[900,.72],[1500,.9],[2500,1],[3500,.97],[4500,.85],[5600,.66]]};
const def=JB.load(fs.readFileSync(__dirname+'/../assets/jbeam/b150.jbeam','utf8'));
async function main(){
 if(mode==='wasm'){const ok=await JB.initWasm(fs.readFileSync(__dirname+'/../assets/physics.wasm'));if(!ok){console.log('wasm failed',JB.wasmError);return}}else JB.forceJS=true;
 for(const setup of [{n:'stock',v:{tr:.385}},{n:'crawler',v:{tr:.44,lift:.17,track:.12,ballast:8,kF:40000,kR:46000,cF:3600,cR:3500,arbF:5200,arbR:4200}},{n:'derby',v:{tr:.385,cage:1,attDef:900,attStr:1500,kF:38000,kR:42000,cF:2600,cR:2500,arbF:900,arbR:600}}]){
  const world=new JB.World({N,CS,HALF,pos,statics:[]}),C=JB.compile(def,setup.v,{dt});const veh=new V.Vehicle(C,world,{eng:E,tq:430,mu:1}),s=veh.soft,IN=veh.IN;s.selfOn=SELF;veh.reset(0,.9,-150,0);
  const t0=Date.now();for(let i=0;i<HZ*2;i++)veh.step(dt);s.fit();const ride=s.pos[1];
  IN.live=1;IN.gearSel=1;IN.thr=1;const sp=()=>{let p=0,M=0;for(let i=0;i<C.nn;i++){p+=C.mass[i]*s.v[i*3+2];M+=C.mass[i]}return p/M*2.237};
  for(let i=0;i<HZ*8;i++)veh.step(dt);const s8=sp(),g=veh.curG;
  IN.thr=.4;for(let i=0;i<HZ*3;i++)veh.step(dt);const q0=s.q,y0=Math.atan2(2*(q0[0]*q0[2]+q0[3]*q0[1]),1-2*(q0[0]*q0[0]+q0[1]*q0[1]));
  IN.steer=.5;for(let i=0;i<HZ*2;i++)veh.step(dt);const q1=s.q,y1=Math.atan2(2*(q1[0]*q1[2]+q1[3]*q1[1]),1-2*(q1[0]*q1[0]+q1[1]*q1[1]));
  IN.steer=0;IN.thr=0;IN.brk=1;for(let i=0;i<HZ*5;i++)veh.step(dt);
  const ms=Date.now()-t0,nan=s.x.some(v=>!isFinite(v));let br=0;for(let b=0;b<C.nb;b++)if(!s.alive[b])br++;
  console.log(setup.n.padEnd(8),HZ+'Hz',mode,'| ride',ride.toFixed(3),'| 8s accel',s8.toFixed(0),'mph gear',g,'| yaw change',(y1-y0).toFixed(2),'| brake to',sp().toFixed(1),'mph | broken',br,'nan',nan,'| cpu ms/sim-s',(ms/20).toFixed(0),'| clamped beams',C.nclamped);
 }}
main();
