const JB=require('../assets/jbeam.js'), V=require('../assets/vehicle.js'), fs=require('fs');
const N=40,CS=6,HALF=N*CS/2,VV=N+1; const pos=new Float32Array(VV*VV*3);
for(let i=0;i<VV;i++)for(let j=0;j<VV;j++){const o=(i*VV+j)*3;pos[o]=-HALF+i*CS;pos[o+1]=0;pos[o+2]=-HALF+j*CS;}
const world=new JB.World({N,CS,HALF,pos,statics:[]});const C=JB.compile(JB.load(fs.readFileSync('assets/jbeam/b150.jbeam','utf8')),{});
const E={idle:850,stall:300,startRpm:240,redline:5600,inertia:.32,damping:.3,torqueScale:1,tq:[[0,.35],[500,.5],[900,.72],[1500,.9],[2500,1],[3500,.97],[4500,.85],[5600,.66]]};
const veh=new V.Vehicle(C,world,{eng:E,tq:430,mu:1});veh.reset(0,.9,0,0);const dt=1/960;for(let i=0;i<2400;i++)veh.step(dt);const s=veh.soft;
for(const [n,dx,dy,dz] of [['ho11',0,1.2,0],['fb1',0,0,1.5],['cr1L',2,0,0]]){const i=C.idx.get(n),k=i*3,x0=[s.x[k],s.x[k+1],s.x[k+2]];
 s.drag={i,x:x0[0]+dx,y:x0[1]+dy,z:x0[2]+dz,k:9000,max:32000};for(let t=0;t<960;t++)veh.step(dt);
 console.log(n,'pulled toward',[dx,dy,dz].join(','),'moved',[0,1,2].map(q=>(s.x[k+q]-x0[q]).toFixed(2)).join(','),'| car speed',veh.spd.toFixed(2),'nan',s.x.some(v=>!isFinite(v)),'broken',s.alive.reduce((a,b)=>a+(b?0:1),0));
 s.drag=null;for(let t=0;t<1500;t++)veh.step(dt);}
