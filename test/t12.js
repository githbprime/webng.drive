const JB=require('../assets/jbeam.js'), V=require('../assets/vehicle.js'), fs=require('fs');
const N=40,CS=6,HALF=N*CS/2,VV=N+1; const pos=new Float32Array(VV*VV*3);
for(let i=0;i<VV;i++)for(let j=0;j<VV;j++){const o=(i*VV+j)*3;pos[o]=-HALF+i*CS;pos[o+1]=0;pos[o+2]=-HALF+j*CS;}
const world=new JB.World({N,CS,HALF,pos,statics:[]});const def=JB.load(fs.readFileSync('assets/jbeam/b150.jbeam','utf8'));
const E={idle:850,stall:300,startRpm:240,redline:5600,inertia:.32,damping:.3,torqueScale:1,tq:[[0,.35],[500,.5],[900,.72],[1500,.9],[2500,1],[3500,.97],[4500,.85],[5600,.66]]};
const dt=1/960,C=JB.compile(def,{tr:.385},{dt});const v=new V.Vehicle(C,world,{eng:E,tq:430,mu:1});v.reset(0,+process.argv[2]||.9,0,0);const s=v.soft;
const L=[];for(let k=0;k<12;k++){for(let i=0;i<480;i++)v.step(dt);s.fit();L.push(((k+1)*.5)+'s:'+s.pos[1].toFixed(3));}console.log(L.join(' '));
const d=new Float64Array(C.nn*3);s.localDisp(d);console.log(['cb1L','cr1L','cs1L','f1Lt','f3Lt','bf11','ho11','e1','t1','k1'].map(n=>n+' dy '+(d[C.idx.get(n)*3+1]*1000).toFixed(0)+'mm').join(' | '));
const pl=[];for(let b=0;b<C.nb;b++){const r=(s.l0[b]-C.bl0[b])/C.bl0[b];if(Math.abs(r)>.01)pl.push([Math.abs(r),C.names[C.ba[b]]+'-'+C.names[C.bb[b]],C.groups[C.bg[b]].name,(C.bdef[b]/1e3)|0,(r*100).toFixed(0)+'%']);}
pl.sort((a,b)=>b[0]-a[0]);console.log(pl.length,'plastic beams; worst:',pl.slice(0,14).map(a=>a[1]+'['+a[2]+' def '+a[3]+'kN '+a[4]+']').join(' '));
const dead=[];for(let b=0;b<C.nb;b++)if(!s.alive[b])dead.push(C.names[C.ba[b]]+'-'+C.names[C.bb[b]]+'['+C.groups[C.bg[b]].name+' str '+(C.bstr[b]/1e3|0)+'kN]');console.log('dead beams',dead.length,dead.slice(0,12).join(' '));
