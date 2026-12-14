const JB=require('../assets/jbeam.js'), V=require('../assets/vehicle.js'), fs=require('fs');
const N=60,CS=6,HALF=N*CS/2,VV=N+1; const pos=new Float32Array(VV*VV*3);
for(let i=0;i<VV;i++)for(let j=0;j<VV;j++){const o=(i*VV+j)*3;pos[o]=-HALF+i*CS;pos[o+1]=0;pos[o+2]=-HALF+j*CS;}
const world=new JB.World({N,CS,HALF,pos,statics:[]});
const C=JB.compile(JB.load(fs.readFileSync('assets/jbeam/b150.jbeam','utf8')),{});
const E={idle:850,stall:300,startRpm:240,redline:5600,inertia:.32,damping:.3,torqueScale:1,tq:[[0,.35],[500,.5],[900,.72],[1500,.9],[2500,1],[3500,.97],[4500,.85],[5600,.66]]};
const veh=new V.Vehicle(C,world,{eng:E,tq:430,mu:1}); const s=veh.soft; veh.reset(0,0.9,-150,0);const dt=1/960;const IN=veh.IN;
for(let i=0;i<2000;i++)veh.step(dt);
IN.live=1;IN.gearSel=1;
const sp=()=>{let p=0,M=0;for(let i=0;i<C.nn;i++){p+=C.mass[i]*s.v[i*3+2];M+=C.mass[i];}return p/M*2.237};
let t=0;const L=[];
for(let k=0;k<30;k++){IN.thr=Math.min(1,k*.15);for(let i=0;i<480;i++){veh.step(dt);}t+=.5;if(k%2==1)L.push(t.toFixed(0)+'s:'+sp().toFixed(0)+'mph/g'+veh.curG+'/'+(veh.engine.rpm|0));}
console.log(L.join('  '));
// steering
IN.thr=.4;for(let i=0;i<960*3;i++)veh.step(dt);const q=s.q;const y0=Math.atan2(2*(q[0]*q[2]+q[3]*q[1]),1-2*(q[0]*q[0]+q[1]*q[1]));
IN.steer=.5;for(let i=0;i<960*2;i++)veh.step(dt);const q2=s.q;const y1=Math.atan2(2*(q2[0]*q2[2]+q2[3]*q2[1]),1-2*(q2[0]*q2[0]+q2[1]*q2[1]));
console.log('speed',sp().toFixed(0),'mph; steer +0.5 for 2 s changed yaw by',(y1-y0).toFixed(2),'rad (negative = right)');
console.log('front wheel toe angles', [0,1].map(i=>{const w=veh.W[i];return Math.atan2(w.zx,w.zz).toFixed(2)}).join(' '));
IN.steer=0;IN.thr=0;IN.brk=1;let d0=s.com[2];for(let i=0;i<960*6;i++)veh.step(dt);console.log('braked to',sp().toFixed(1),'mph after 6 s; moved m',(s.com[2]-d0).toFixed(0));
