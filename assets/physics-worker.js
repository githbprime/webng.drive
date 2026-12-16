// WebNG.drive physics thread. Runs the JBeam node-beam solver (assets/physics.wasm, built from assets/physics-rs; JS fallback in assets/jbeam.js + jbeam-ext.js)
// and the vehicle layer (assets/vehicle.js) at a fixed rate (default 2000 Hz, message 'hz' changes it).
// The page sends driver input and commands and receives a state snapshot (~120 per second): model origin pose, wheel poses, engine state,
// per-node displacement in model space (the render skin), per-group damage, and contact events.
// Messages in:  load, init, veh, in, hz, tp, repair, upright, release, steps, mu, nodes, drag, self
// Messages out: loaded, ready (be = 'wasm' | 'js'), snap, err, hzchg
'use strict';
importScripts('jbeam.js', 'jbeam-ext.js', 'vehicle.js');
const JB = self.JB, WV = self.WNGVehicle;
let HZ = 2000, FD = 1 / HZ; const MAXS = 64;
let world = null, def = null, C0 = null, C = null, veh = null, cfg = null, ts = 1, paused = true, acc = 0, lastPost = 0, lastT = performance.now();
let nodesOn = false, lu = null, dmg = null, att = null, spawn = [0, 1, 0, 0], selfOn = true, lag = 0;
const hits = [], evs = [];
// the WASM module loads while the page is still building the world; messages wait for it (and fall back to the JS solver if it is missing or fails)
const wasmP = JB.loadWasm('physics.wasm').then(ok => { if (!ok) console.warn('physics.wasm not used, JS solver runs instead:', JB.wasmError); return ok; });
let chain = wasmP.catch(() => false);

function build(c, keepPose) {
  cfg = c; const vars = Object.assign({}, c.vars || {});
  C = JB.compile(def, vars, { dt: FD });
  let x = spawn[0], y = spawn[1], z = spawn[2], yaw = spawn[3];
  if (keepPose && veh) { const p = veh.soft.pos, q = veh.soft.q; x = p[0]; y = p[1] + .25; z = p[2]; yaw = Math.atan2(2 * (q[0] * q[2] + q[3] * q[1]), 1 - 2 * (q[0] * q[0] + q[1] * q[1])); }
  veh = new WV.Vehicle(C, world, { vars: C.vars, eng: c.eng, tq: c.tq, mu: c.mu, awd: c.awd, lock: c.lock });
  veh.soft.selfOn = selfOn;
  veh.reset(x, y, z, yaw);
  lu = new Float32Array(C.nn * 3); dmg = new Float32Array(C.groups.length); att = new Float32Array(C.groups.length);
}
function snap(stepsDone) {
  if (!veh) return;
  const s = veh.soft, C_ = s.C; s.fit(); s.localDisp(lu, C0.rx); s.groupDamage(dmg, att);
  const ci = s.coreIdx; let vx = 0, vy = 0, vz = 0, M = 0; for (let k = 0; k < ci.length; k++) { const i = ci[k], m = C_.mass[i]; vx += m * s.v[i * 3]; vy += m * s.v[i * 3 + 1]; vz += m * s.v[i * 3 + 2]; M += m; }
  const wh = new Float64Array(36); veh.wheelSnapshot(wh);
  const h = s.hits.splice(0); for (const e of h) if (hits.length < 40) hits.push({ x: e.x, y: e.y, z: e.z, nx: e.nx, ny: e.ny, nz: e.nz, vc: e.vc, vt: e.vt, pen: e.pen, me: e.vc > 1e-3 ? e.J / e.vc : e.me, add: e.add, bp: s.pos.slice(), q: s.q.slice() });
  for (const e of veh.engine.events.splice(0)) evs.push(e);
  let nxw = null, nst = null, tr = [];
  if (nodesOn) { nxw = new Float32Array(s.x); nst = new Float32Array(C_.nb); tr.push(nxw.buffer, nst.buffer);
    for (let b = 0; b < C_.nb; b++) { if (!s.alive[b]) { nst[b] = 9; continue; } const a = C_.ba[b] * 3, c = C_.bb[b] * 3, L = Math.hypot(s.x[a] - s.x[c], s.x[a + 1] - s.x[c + 1], s.x[a + 2] - s.x[c + 2]); nst[b] = (L - s.l0[b]) / C_.bl0[b]; } }
  const luc = new Float32Array(lu), dc = new Float32Array(dmg), ac = new Float32Array(att);
  postMessage({ t: 'snap', p: s.pos.slice(), q: s.q.slice(), v: [vx / M, vy / M, vz / M], w: [0, 0, 0], wh, rpm: veh.engine.rpm, gear: veh.curG, run: veh.engine.run ? 1 : 0, fwE: veh.fwE, steer: veh.steer, curG: veh.curG, steerSign: 1, simT: veh.simT, deb: new Float64Array(0),
    hits: hits.splice(0), lands: veh.lands.splice(0), synth: [], ev: evs.splice(0), steps: !!stepsDone, lu: luc, dmg: dc, att: ac, thr: veh.engine.thrOut || 0, nxw, nst }, [wh.buffer, luc.buffer, dc.buffer, ac.buffer, ...tr]);
  lastPost = performance.now();
}
function settle(sec) { const n = Math.round(HZ * sec); for (let i = 0; i < n; i++) veh.step(FD); }
function setHz(h) { HZ = Math.min(3000, Math.max(800, Math.round(h) || 2000)); FD = 1 / HZ; }

function handle(m) {
  try {
    switch (m.t) {
      case 'load': postMessage({ t: 'loaded' }); break;
      case 'init': {
        if (m.hz) setHz(m.hz);
        world = new JB.World({ N: m.N, CS: m.CS, HALF: m.HALF, pos: m.pos, statics: m.statics });
        def = JB.load(m.jbeam); C0 = JB.compile(def, {}, { dt: FD, self: false }); spawn = [m.spawn[0], m.spawn[1], 0, 0];
        build(m.veh, false);
        settle(1.2);   // warm start: let the suspension settle during the loading screen so the first frame is already at ride height
        acc = 0; snap(); postMessage({ t: 'ready', nn: C.nn, nb: C.nb, ms: 0, hz: HZ, be: JB.wasmReady && !JB.forceJS ? 'wasm' : 'js', werr: JB.wasmError || '' }); break; }
      case 'veh': if (world) { build(m.veh, true); settle(.5); snap(); } break;
      case 'in': if (veh) { Object.assign(veh.IN, m.v); ts = Math.min(1, Math.max(.05, m.ts || 1)); paused = !!m.paused; } break;
      case 'hz': if (world && def && m.hz && Math.abs(m.hz - HZ) > 1) { setHz(m.hz); C0 = JB.compile(def, {}, { dt: FD, self: false }); build(cfg, true); settle(.5); acc = 0; snap(); postMessage({ t: 'hzchg', hz: HZ }); } break;
      case 'self': selfOn = !!m.on; if (veh) veh.soft.selfOn = selfOn; break;
      case 'tp': if (veh) { veh.soft.drag = null; veh.reset(m.x, m.y, m.z, m.yaw); if (m.vx || m.vy || m.vz) { const v = veh.soft.v; for (let i = 0; i < C.nn; i++) { v[i * 3] = m.vx || 0; v[i * 3 + 1] = m.vy || 0; v[i * 3 + 2] = m.vz || 0; } veh.W.forEach(w => w.om = Math.hypot(m.vx || 0, m.vz || 0) / veh.R); } spawn = [m.x, m.y, m.z, m.yaw]; snap(); } break;
      case 'repair': if (veh) { const p = veh.soft.pos; veh.reset(p[0], p[1] + .3, p[2], Math.atan2(2 * (veh.soft.q[0] * veh.soft.q[2] + veh.soft.q[3] * veh.soft.q[1]), 1 - 2 * (veh.soft.q[0] * veh.soft.q[0] + veh.soft.q[1] * veh.soft.q[1]))); snap(); } break;
      case 'upright': if (veh) { veh.upright(m.dy || 1.1); snap(); } break;
      case 'release': if (veh) for (const n of m.groups) { const g = C.gid.get(n); if (g !== undefined) veh.soft.release(g); } break;
      case 'nodes': nodesOn = !!m.on; if (!nodesOn && veh) veh.soft.drag = null; break;
      case 'drag': if (veh) veh.soft.drag = m.i >= 0 ? { i: m.i, x: m.x, y: m.y, z: m.z, k: 9000, max: 32000 } : null; break;
      case 'steps': if (veh) { for (let i = 0; i < m.n; i++) veh.step(FD); snap(true); } break;
      case 'mu': if (veh) veh.setMu(m.i, m.mu, m.roll || 0); break;
    }
  } catch (err) { postMessage({ t: 'err', m: (m && m.t) + ': ' + String((err && err.stack) || err) }); }
}
onmessage = e => { const m = e.data; chain = chain.then(() => handle(m)); };

// fixed-step loop, independent of the page frame rate. If the device cannot keep up (the step cap is hit again and again) the rate steps down by 20 % and the vehicle is rebuilt at the new rate.
setInterval(() => {
  const now = performance.now(), dt = Math.min(.05, (now - lastT) / 1000); lastT = now;
  if (!veh) return;
  if (!paused) {
    acc += dt * ts; let n = 0;
    try { while (acc >= FD && n < MAXS) { veh.step(FD); acc -= FD; n++; } } catch (err) { postMessage({ t: 'err', m: 'step: ' + ((err && err.stack) || err) }); paused = true; }
    if (n === MAXS) { acc = 0; if (++lag > 90 && HZ > 1000) { lag = 0; chain = chain.then(() => handle({ t: 'hz', hz: Math.max(1000, HZ * .8) })); } } else if (lag > 0) lag -= .5;
    if (now - lastPost >= 8) snap();
  } else if (now - lastPost >= 100) snap();
}, 3);
