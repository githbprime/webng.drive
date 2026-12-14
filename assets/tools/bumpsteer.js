// Kinematic solve of the front knuckle through suspension travel; scans the rack node (rk) for the least bump steer.
const JB=require('../assets/jbeam.js'),fs=require('fs');const C=JB.compile(JB.load(fs.readFileSync('assets/jbeam/b150.jbeam','utf8')),{});
const P=n=>[0,1,2].map(k=>C.rx[C.idx.get(n)*3+k]);const kb0=P('kbL'),KN={kb:P('kbL'),kt:P('ktL'),ka:P('kaL'),hi:P('hiL'),ho:P('hoL'),kf:P('kfL')};
const FX={lmf:P('lmfL'),lmr:P('lmrL'),umf:P('umfL'),umr:P('umrL')};const d=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
function rotv(r,v){const th=Math.hypot(...r);if(th<1e-12)return v.slice();const k=r.map(x=>x/th),c=Math.cos(th),s=Math.sin(th),kv=k[0]*v[0]+k[1]*v[1]+k[2]*v[2],cr=[k[1]*v[2]-k[2]*v[1],k[2]*v[0]-k[0]*v[2],k[0]*v[1]-k[1]*v[0]];return v.map((x,i)=>x*c+cr[i]*s+k[i]*kv*(1-c));}
const place=(q,n)=>{const v=KN[n],r=rotv(q.slice(3),[v[0]-kb0[0],v[1]-kb0[1],v[2]-kb0[2]]);return [r[0]+kb0[0]+q[0],r[1]+kb0[1]+q[1],r[2]+kb0[2]+q[2]]};
function solve(rk,drop){const L={a:d(KN.kb,FX.lmf),b:d(KN.kb,FX.lmr),c:d(KN.kt,FX.umf),d:d(KN.kt,FX.umr),e:d(KN.ka,rk)};let q=[0,-drop,0,0,0,0];
 const res=q=>{const kb=place(q,'kb'),kt=place(q,'kt'),ka=place(q,'ka');return [d(kb,FX.lmf)-L.a,d(kb,FX.lmr)-L.b,d(kt,FX.umf)-L.c,d(kt,FX.umr)-L.d,d(ka,rk)-L.e,kb[1]-(kb0[1]-drop)];};
 for(let it=0;it<40;it++){const f=res(q);if(Math.max(...f.map(Math.abs))<1e-10)break;const J=[];for(let j=0;j<6;j++){const q2=q.slice();q2[j]+=1e-6;const f2=res(q2);J.push(f2.map((v,i)=>(v-f[i])/1e-6));}
  const A=f.map((_,i)=>J.map(col=>col[i]));const b=f.map(v=>-v);for(let i=0;i<6;i++){let p=i;for(let r=i+1;r<6;r++)if(Math.abs(A[r][i])>Math.abs(A[p][i]))p=r;[A[i],A[p]]=[A[p],A[i]];[b[i],b[p]]=[b[p],b[i]];for(let r=i+1;r<6;r++){const m=A[r][i]/A[i][i];for(let c=i;c<6;c++)A[r][c]-=m*A[i][c];b[r]-=m*b[i];}}
  const x=[0,0,0,0,0,0];for(let i=5;i>=0;i--){let s=b[i];for(let c=i+1;c<6;c++)s-=A[i][c]*x[c];x[i]=s/A[i][i];}q=q.map((v,i)=>v+x[i]);}
 const hi=place(q,'hi'),ho=place(q,'ho'),kt=place(q,'kt'),kb=place(q,'kb');return {q,kf:place(q,'kf'),toe:Math.atan2(-(ho[2]-hi[2]),ho[0]-hi[0])*57.3,camber:Math.atan2(ho[1]-hi[1],ho[0]-hi[0])*57.3,err:Math.max(...res(q).map(Math.abs))};}
const rk0=P('rkL');console.log('current rk',rk0.map(v=>v.toFixed(2)).join(','));
const curve=rk=>[-.07,-.035,0,.035,.07,.12].map(dp=>solve(rk,dp));
const show=(rk)=>console.log(rk.map(v=>v.toFixed(2)).join(','),'toe over travel (droop -> bump):',curve(rk).map(c=>c.toe.toFixed(1)+'('+c.camber.toFixed(0)+')').join(' '));
show(rk0);
let best=null;for(let x=.25;x<=.55;x+=.02)for(let y=-.62;y<=-.0;y+=.02)for(let z=1.2;z<=1.7;z+=.05){const rk=[x,y,z];const c=curve(rk);if(c.some(v=>v.err>1e-6))continue;const spread=Math.max(...c.map(v=>Math.abs(v.toe-c[2].toe)));if(!best||spread<best.s)best={s:spread,rk};}
console.log('best rk');show(best.rk);console.log('spread deg',best.s.toFixed(2));

// second tie rod (kf -> rkf): keep its length constant over travel for the chosen rk
const kf0=P('kfL'),cv=curve(best.rk);let b2=null;
for(let x=.3;x<=.6;x+=.02)for(let y=-.5;y<=.1;y+=.02)for(let z=1.5;z<=2.1;z+=.04){const r=[x,y,z],L0=d(kf0,r);let e=0;for(const c of cv)e=Math.max(e,Math.abs(d(c.kf,r)-L0));
 const lev=d(kf0,r);if(lev<.22||lev>.45)continue;if(!b2||e<b2.e)b2={e,r};}
console.log('best rkf',b2.r.map(v=>v.toFixed(2)).join(','),'max length change over travel (mm)',(b2.e*1000).toFixed(1),'rod length',d(kf0,b2.r).toFixed(2));
console.log('current rkf',P('rkfL').map(v=>v.toFixed(3)).join(','),'change (mm)',(Math.max(...cv.map(c=>Math.abs(d(c.kf,P('rkfL'))-d(kf0,P('rkfL')))))*1000).toFixed(1));
