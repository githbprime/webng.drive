const JB=require('../assets/jbeam.js'), V=require('../assets/vehicle.js'), fs=require('fs');
const N=60,CS=6,HALF=N*CS/2,VV=N+1; const pos=new Float32Array(VV*VV*3);
for(let i=0;i<VV;i++)for(let j=0;j<VV;j++){const o=(i*VV+j)*3;pos[o]=-HALF+i*CS;pos[o+1]=0;pos[o+2]=-HALF+j*CS;}
const q=[0,0,0,1];const kind=process.argv[2]||'wall', spd=+(process.argv[3]||14);
const statics=kind==='wall'?[{s:'box',a:[6,2,.5],p:[0,1.5,40],q,fr:.9}]:kind==='pole'?[{s:'box',a:[.35,3.5,.35],p:[0.45,2,40],q,fr:.9}]:[];
const world=new JB.World({N,CS,HALF,pos,statics});
const C=JB.compile(JB.load(fs.readFileSync('assets/jbeam/b150.jbeam','utf8')),{});
const E={idle:850,stall:300,startRpm:240,redline:5600,inertia:.32,damping:.3,torqueScale:1,tq:[[0,.35],[500,.5],[900,.72],[1500,.9],[2500,1],[3500,.97],[4500,.85],[5600,.66]]};
const veh=new V.Vehicle(C,world,{eng:E,tq:430,mu:1}); const s=veh.soft; veh.reset(0,0.9,20,0);const dt=1/960;
for(let i=0;i<1500;i++)veh.step(dt);
for(let i=0;i<C.nn;i++)s.v[i*3+2]=spd; veh.W.forEach(w=>w.om=spd/.385);
let peak=0,lastv=spd,t=0,hitT=-1;const gs=[];
for(let i=0;i<960*3;i++){veh.step(dt);t+=dt;let p=0,M=0;for(let k=0;k<C.nn;k++){p+=C.mass[k]*s.v[k*3+2];M+=C.mass[k];}const v=p/M;if(i%8==0){const a=(v-lastv)/(8*dt);lastv=v;if(hitT<0&&a<-30)hitT=t;if(hitT>=0&&t-hitT<.4)peak=Math.min(peak,a);}
 if(i%96==0&&hitT>=0&&t-hitT<.5)gs.push((v).toFixed(1));}
s.fit();const d=new Float64Array(C.nn*3);s.localDisp(d);const w=[];for(let i=0;i<C.nn;i++)w.push([d[i*3+2],C.names[i]]);w.sort((a,b)=>a[0]-b[0]);
console.log(kind,spd,'m/s: peak decel',(peak/9.81).toFixed(1),'g; speed trace after impact',gs.join(' '));
console.log('most pushed back (body z, m):',w.slice(0,6).map(a=>a[1]+':'+a[0].toFixed(2)).join(' '));
let br=0,pl=0;for(let b=0;b<C.nb;b++){if(!s.alive[b])br++;else if(Math.abs(s.l0[b]-C.bl0[b])>.02*C.bl0[b])pl++;}
const dm=new Float64Array(C.groups.length);s.groupDamage(dm);console.log('broken beams',br,'plastic beams',pl,'nan',s.x.some(v=>!isFinite(v)),'final speed',veh.spd.toFixed(2));
console.log(C.groups.map((g,i)=>dm[i]>.05?g.name+':'+dm[i].toFixed(2):'').filter(Boolean).join(' '));
let mx=0,who='';for(let i=0;i<C.nn;i++){const m=Math.hypot(d[i*3],d[i*3+1],d[i*3+2]);if(m>mx){mx=m;who=C.names[i];}}console.log('max node displacement',mx.toFixed(2),who);
