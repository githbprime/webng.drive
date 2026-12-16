const JB=require('../assets/jbeam.js'), V=require('../assets/vehicle.js'), fs=require('fs');
const N=80,CS=6,HALF=N*CS/2,VV=N+1; const pos=new Float32Array(VV*VV*3);
for(let i=0;i<VV;i++)for(let j=0;j<VV;j++){const o=(i*VV+j)*3;pos[o]=-HALF+i*CS;pos[o+1]=0;pos[o+2]=-HALF+j*CS;}
const world=new JB.World({N,CS,HALF,pos,statics:[]});
const def=JB.load(fs.readFileSync('assets/jbeam/b150.jbeam','utf8'));
const E={idle:850,stall:300,startRpm:240,redline:5600,inertia:.32,damping:.3,torqueScale:1,tq:[[0,.35],[500,.5],[900,.72],[1500,.9],[2500,1],[3500,.97],[4500,.85],[5600,.66]]};
const SET={stock:{r:.385,tq:430,awd:0,lock:0,mu:1,vars:{tr:.385}},
 crawler:{r:.44,tq:520,awd:1,lock:2,mu:.85,vars:{tr:.44,lift:.17,track:.12,ballast:8,kF:40000,kR:46000,cF:3600,cR:3500,arbF:5200,arbR:4200}},
 oldcrawler:{r:.44,tq:520,awd:1,lock:2,mu:1.1,vars:{tr:.44,lift:.17,kF:40000,kR:46000,cF:3600,cR:3500,arbF:250,arbR:250}},
 drift:{r:.385,tq:620,awd:0,lock:1,mu:.85,vars:{tr:.385,lift:-.07,kF:78000,kR:84000,cF:4600,cR:4400,arbF:3600,arbR:2200}},
 derby:{r:.385,tq:470,awd:0,lock:0,mu:1,vars:{tr:.385,cage:1,attDef:900,attStr:1500,kF:38000,kR:42000,cF:2600,cR:2500,arbF:900,arbR:600}}};
const dt=1/960;
function mk(name){const c=SET[name],C=JB.compile(def,c.vars,{dt});const veh=new V.Vehicle(C,world,{eng:E,tq:c.tq,mu:c.mu,awd:c.awd,lock:c.lock});veh.reset(0,1.2,0,0);for(let i=0;i<2400;i++)veh.step(dt);return veh;}
for(const name of ['stock','crawler','oldcrawler','drift']){
  const veh=mk(name),s=veh.soft,IN=veh.IN;s.fit();const hub0=s.pos[1];
  IN.live=1;IN.gearSel=1;IN.thr=0;const tgt=+(process.argv[2]||10);let minUp=1;
  const drive=(steer,secs,sample)=>{for(let i=0;i<960*secs;i++){IN.steer=steer;IN.thr=Math.max(0,Math.min(1,(tgt-veh.spd)*.35+.12));veh.step(dt);if(sample&&!(i%48)){s.fit();minUp=Math.min(minUp,s.R[4]);}}};
  drive(0,14,false);const v0=veh.spd;drive(1,6,true);
  const dm=new Float64Array(veh.C.groups.length);s.groupDamage(dm);
  console.log(name.padEnd(10),'target',(tgt*2.237).toFixed(0),'mph |','ride height (origin y over ground)',(hub0).toFixed(2),'| speed entering turn',(v0*2.237).toFixed(0),'mph | min body-up y during full-lock turn',minUp.toFixed(2),minUp<.5?'(TIPPED)':'(stayed down)','| wheels lifted?',veh.W.map(w=>w.contact).join(''));
}
// derby: do the loose panels hold or fall?
{const veh=mk('derby'),s=veh.soft,C=veh.C;const dm=new Float64Array(C.groups.length),at=new Float64Array(C.groups.length);s.groupDamage(dm,at);
 const g=n=>at[C.gid.get(n)].toFixed(2);console.log('derby attach after settle: hood',g('hood'),'doorL',g('doorL'),'tailgate',g('tailgate'),'cab',g('cab'));
 for(const n of ['hood','doorL','doorR','tailgate'])s.release(C.gid.get(n));for(let i=0;i<960*3;i++)veh.step(dt);
 s.fit();const d=new Float64Array(C.nn*3);s.localDisp(d);const hn=C.idx.get('ho11');console.log('after release: hood node 1.1 offset from body',Math.hypot(d[hn*3],d[hn*3+1],d[hn*3+2]).toFixed(2),'m; hood attach',(s.groupDamage(dm,at),at[C.gid.get('hood')]).toFixed(2), 'nan',s.x.some(v=>!isFinite(v)));}
