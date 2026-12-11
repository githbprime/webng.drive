// WebNG.drive physics thread. Owns the Jolt world, the chassis, the vehicle constraint, the engine/gearbox control, debris bodies and the fixed-step loop.
// The page (render thread) sends driver input and commands, and receives a state snapshot (transforms, velocities, wheels, engine, contact hits) roughly every 8 ms.
// Messages in:  load, init, veh, in, hz, tp, steps, shape, nudge, deb, rmdeb, wf, mu
// Messages out: loaded, ready, snap, err
'use strict';
let J = null, ji = null, phys = null, bi = null, body = null, con = null, ctrl = null, vlst = null, E = null, C = null, DRV = { awd: 0, lock: 0 }, wBroke = [0, 0, 0, 0], FRIC = true;
let FD = 1 / 240, MAXS = 8, ts = 1, paused = true, acc = 0, simT = 0, lastHitT = 0, stepN = 0, wrC = 0, cd = 0, bodyPtr = 0, CL = false, world = false, UPV = null, RTV = null, FV = null;
const IN = { live: 0, thr: 0, thrA: 0, brk: 0, hand: 0, steer: 0, analog: 0, gearSel: 0, ign: 1, blocked: 0, pf: 1, sb: 0, bk: 1, clutchF: 1, rollK: 0 };
let thrP = 0, steer = 0, steerSign = 1, cal = 0, calLock = false, gHold = 0, shT = 0, curG = 0, fg = 1, fwE = 0;
const THR_RISE = 2.5;   // keyboard throttle: 0 to 100% in 0.4 s of game time, instant release
const eng = { run: true, cr: 0, st: 0 }, hits = [], lands = [], synth = [], evs = [], deb = new Map(), vyBuf = new Float32Array(32);
const clamp = (x, a, b) => Math.min(b, Math.max(a, x)), lerp = (a, b, t) => a + (b - a) * t;
const rotv = (q, x, y, z) => { const ux = q.y * z - q.z * y, uy = q.z * x - q.x * z, uz = q.x * y - q.y * x; return [x + 2 * (q.w * ux + q.y * uz - q.z * uy), y + 2 * (q.w * uy + q.z * ux - q.x * uz), z + 2 * (q.w * uz + q.x * uy - q.y * ux)]; };
const GR = [0, 2.66, 1.78, 1.3, 1, .74];

async function loadJ(urls) {
  let err;
  for (let t = 0; t < 2; t++) for (const u of urls) {
    try { const m = await import(u); const f = [m.default, m.JoltInit, m.initJolt, m.Jolt].find(x => typeof x === 'function'); if (f) return await f(); } catch (e) { err = e; }
    try { importScripts(u); const f = self.JoltInit || self.initJolt; if (typeof f === 'function') return await f(); } catch (e) { err = e; }
  }
  throw err || new Error('no Jolt init function found');
}

// ---------------------------------------------------------------- world
function addStatic(s) {
  let sh;
  if (s.s === 'box') sh = new J.BoxShape(new J.Vec3(s.a[0], s.a[1], s.a[2]));
  else if (s.s === 'caps') sh = new J.CapsuleShape(s.a[0], s.a[1]);
  else { try { sh = new J.CylinderShape(s.a[0], s.a[1]); } catch (e) { sh = new J.BoxShape(new J.Vec3(s.a[1] * .9, s.a[0], s.a[1] * .9)); } }
  const bs = new J.BodyCreationSettings(sh, new J.RVec3(s.p[0], s.p[1], s.p[2]), new J.Quat(s.q[0], s.q[1], s.q[2], s.q[3]), J.EMotionType_Static, 0);
  bs.mFriction = s.fr || .9; bi.CreateAndAddBody(bs, J.EActivation_DontActivate);
}
function WP(p, T) { return typeof p === 'number' ? J.wrapPointer(p, T) : p; }
function vAt(b, x, y, z) {
  const l = b.GetLinearVelocity(), w = b.GetAngularVelocity(), c = b.GetCenterOfMassPosition(), rx = x - c.GetX(), ry = y - c.GetY(), rz = z - c.GetZ(), wx = w.GetX(), wy = w.GetY(), wz = w.GetZ();
  return [l.GetX() + wy * rz - wz * ry, l.GetY() + wz * rx - wx * rz, l.GetZ() + wx * ry - wy * rx];
}
function initWorld(d) {
  const set = new J.JoltSettings(), pf = new J.ObjectLayerPairFilterTable(3); pf.EnableCollision(0, 1); pf.EnableCollision(1, 1); pf.EnableCollision(0, 2); pf.EnableCollision(2, 2);
  const bpi = new J.BroadPhaseLayerInterfaceTable(3, 2); bpi.MapObjectToBroadPhaseLayer(0, new J.BroadPhaseLayer(0)); bpi.MapObjectToBroadPhaseLayer(1, new J.BroadPhaseLayer(1)); bpi.MapObjectToBroadPhaseLayer(2, new J.BroadPhaseLayer(1));
  set.mObjectLayerPairFilter = pf; set.mBroadPhaseLayerInterface = bpi; set.mObjectVsBroadPhaseLayerFilter = new J.ObjectVsBroadPhaseLayerFilterTable(bpi, 2, pf, 3);
  ji = new J.JoltInterface(set); J.destroy(set); phys = ji.GetPhysicsSystem(); bi = phys.GetBodyInterface();
  UPV = new J.Vec3(0, 1, 0); RTV = new J.Vec3(1, 0, 0); FV = new J.Vec3(0, 0, 0);
  { // terrain triangle mesh
    const gp = d.pos, gi = d.idx, tris = new J.TriangleList(); tris.resize(d.N * d.N * 2);
    const f = [0, 1, 2].map(() => new J.Float3(0, 0, 0)); let k = 0;
    const put = (a, b, c) => { const t = tris.at(k++);[a, b, c].forEach((v, q) => { f[q].x = gp[v * 3]; f[q].y = gp[v * 3 + 1]; f[q].z = gp[v * 3 + 2]; t.set_mV(q, f[q]); }); };
    for (let q = 0; q < gi.length; q += 3) put(gi[q], gi[q + 1], gi[q + 2]);
    const bs = new J.BodyCreationSettings(new J.MeshShapeSettings(tris).Create().Get(), new J.RVec3(0, 0, 0), new J.Quat(0, 0, 0, 1), J.EMotionType_Static, 0); bs.mFriction = 1;
    bi.CreateAndAddBody(bs, J.EActivation_DontActivate);
  }
  for (const s of d.statics) addStatic(s);
  // contact listener: exact contact point, normal and closing speed for every chassis hit
  try {
    const cl = new J.ContactListenerJS();
    cl.OnContactValidate = () => J.ValidateResult_AcceptAllContactsForThisBodyPair; cl.OnContactRemoved = () => { };
    const onC = (a, b, m, added) => {
      try {
        a = WP(a, J.Body); b = WP(b, J.Body); const pa = J.getPointer(a), pb = J.getPointer(b); if (!bodyPtr || (pa !== bodyPtr && pb !== bodyPtr) || hits.length > 40) return;
        m = WP(m, J.ContactManifold); const me = pa === bodyPtr, o = me ? b : a, n = m.mWorldSpaceNormal, s = me ? 1 : -1, nx = n.GetX() * s, ny = n.GetY() * s, nz = n.GetZ() * s;
        let cp; try { cp = m.GetWorldSpaceContactPointOn1(0); } catch (e) { const bo = m.mBaseOffset, rl = m.mRelativeContactPointsOn1.at(0); cp = { GetX: () => bo.GetX() + rl.GetX(), GetY: () => bo.GetY() + rl.GetY(), GetZ: () => bo.GetZ() + rl.GetZ() }; }
        const px = cp.GetX(), py = cp.GetY(), pz = cp.GetZ(), a1 = vAt(body, px, py, pz), a2 = vAt(o, px, py, pz), rx = a1[0] - a2[0], ry = a1[1] - a2[1], rz = a1[2] - a2[2], vc = rx * nx + ry * ny + rz * nz;
        let im = 0; try { if (!o.IsStatic()) im = o.GetMotionProperties().GetInverseMass(); } catch (e) { }
        const bp = body.GetPosition(), bq = body.GetRotation();
        hits.push({ x: px, y: py, z: pz, nx, ny, nz, vc, vt: Math.hypot(rx - nx * vc, ry - ny * vc, rz - nz * vc), pen: m.mPenetrationDepth, me: 1 / (1 / 1600 + im), add: added, bp: [bp.GetX(), bp.GetY(), bp.GetZ()], q: [bq.GetX(), bq.GetY(), bq.GetZ(), bq.GetW()] });
        lastHitT = simT;
      } catch (e) { if (!onC.err) { onC.err = 1; postMessage({ t: 'err', m: 'contact listener: ' + e }); } }
    };
    cl.OnContactAdded = (a, b, m) => onC(a, b, m, true); cl.OnContactPersisted = (a, b, m) => onC(a, b, m, false); phys.SetContactListener(cl); CL = true;
  } catch (e) { postMessage({ t: 'err', m: 'ContactListener unavailable, falling back to velocity-delta impacts: ' + e }); }
  // chassis
  const cbs = new J.BodyCreationSettings(mkShape({ zf: 0, zr: 0, xl: 0, xr: 0, yt: 0 }), new J.RVec3(d.spawn[0], d.spawn[1], 0), new J.Quat(0, 0, 0, 1), J.EMotionType_Dynamic, 1);
  cbs.mOverrideMassProperties = J.EOverrideMassProperties_CalculateInertia; cbs.mMassPropertiesOverride.mMass = 1600;
  body = bi.CreateBody(cbs); bi.AddBody(body.GetID(), J.EActivation_Activate);
  try { bodyPtr = J.getPointer(body); } catch (e) { CL = false; }
  world = true;
}
function mkShape(e) {
  const zmax = 2.4 - e.zf, zmin = -2.85 + e.zr, xmax = .93 - e.xl, xmin = -.93 + e.xr, top = 1.03 - e.yt, hz = Math.max(.8, (zmax - zmin) / 2), hx = Math.max(.5, (xmax - xmin) / 2), rh = Math.max(.05, (top - .52) / 2), cx = (xmax + xmin) / 2, cs = new J.StaticCompoundShapeSettings();
  cs.AddShape(new J.Vec3(cx, .035, (zmax + zmin) / 2), new J.Quat(0, 0, 0, 1), new J.BoxShapeSettings(new J.Vec3(hx, .485, hz)));
  cs.AddShape(new J.Vec3(cx, (top + .52) / 2, .11), new J.Quat(0, 0, 0, 1), new J.BoxShapeSettings(new J.Vec3(.84, rh, .51)));
  return new J.OffsetCenterOfMassShapeSettings(new J.Vec3(0, -.3, .1), cs).Create().Get();
}

// ---------------------------------------------------------------- vehicle
const WPOS = [[.77, 1.608], [-.77, 1.608], [.77, -1.608], [-.77, -1.608]];
const LONG = [[0, 0], [.05, 1.1], [.12, 1.25], [.3, 1], [1, .8]], LAT = [[0, 0], [2.5, .85], [6, 1.2], [12, 1.1], [25, .9], [45, .8]];
function curve(c, pts, k) { try { c.Clear(); pts.forEach(([x, y]) => c.AddPoint(x, y * k)); c.Sort(); return true; } catch (e) { return false; } }
function setFric(w, mu, rear) { if (!FRIC) return; if (!(curve(w.mLongitudinalFriction, LONG, mu) && curve(w.mLateralFriction, LAT, mu * (rear ? C.rl : 1)))) FRIC = false; }
function mkTester() {
  try { return new J.VehicleCollisionTesterCastCylinder(1, .1); } catch (e) { }
  try { return new J.VehicleCollisionTesterCastSphere(1, .3); } catch (e) { }
  return new J.VehicleCollisionTesterRay(1);
}
function buildVehicle() {
  const c = C, vs = new J.VehicleConstraintSettings();
  WPOS.forEach(([x, z], i) => {
    const w = new J.WheelSettingsWV(); w.mPosition = new J.Vec3(x, c.y, z);
    w.mMaxSteerAngle = i < 2 ? .52 : 0; w.mMaxHandBrakeTorque = i < 2 ? 0 : 5000; w.mRadius = c.r; w.mWidth = .31; w.mSuspensionMinLength = c.lmin; w.mSuspensionMaxLength = c.lmax;
    try { w.mSuspensionSpring.mFrequency = c.f; w.mSuspensionSpring.mDamping = c.d; } catch (e) { }
    setFric(w, c.mu, i >= 2); if (wBroke[i]) { w.mRadius = .05; w.mWidth = .02; w.mSuspensionMinLength = .02; w.mSuspensionMaxLength = .03; } vs.mWheels.push_back(w);
  });
  try { [[0, 1, c.arbF], [2, 3, c.arbR]].forEach(([l, r, k]) => { const a = new J.VehicleAntiRollBar(); a.mLeftWheel = l; a.mRightWheel = r; a.mStiffness = k; vs.mAntiRollBars.push_back(a); }); } catch (e) { }
  const cs = new J.WheeledVehicleControllerSettings(); cs.mEngine.mMaxTorque = c.tq * E.torqueScale; cs.mEngine.mMinRPM = 0; cs.mEngine.mMaxRPM = E.redline;
  try { cs.mEngine.mInertia = E.inertia; cs.mEngine.mAngularDamping = E.damping; } catch (e) { }
  curve(cs.mEngine.mNormalizedTorque, E.tq.map(([r, t]) => [r / E.redline, t]).filter(p => p[0] <= 1), 1);
  cs.mTransmission.mMode = J.ETransmissionMode_Manual; cs.mDifferentials.clear();
  const dif = (l, r, tr, lk) => { const d = new J.VehicleDifferentialSettings(); d.mLeftWheel = l; d.mRightWheel = r; d.mDifferentialRatio = 3.7; d.mEngineTorqueRatio = tr; d.mLimitedSlipRatio = lk ? 1.02 : 1.4; return d; };
  if (DRV.awd) { cs.mDifferentials.push_back(dif(0, 1, .45, DRV.lock >= 2)); cs.mDifferentials.push_back(dif(2, 3, .55, DRV.lock >= 1)); try { cs.mDifferentialLimitedSlipRatio = DRV.lock >= 2 ? 1.02 : 1.4; } catch (e) { } }
  else cs.mDifferentials.push_back(dif(2, 3, 1, DRV.lock >= 1));
  vs.mController = cs; con = new J.VehicleConstraint(body, vs); con.SetVehicleCollisionTester(mkTester());
  phys.AddConstraint(con); vlst = new J.VehicleConstraintStepListener(con); phys.AddStepListener(vlst); ctrl = J.castObject(con.GetController(), J.WheeledVehicleController);
}
function rebuildVehicle(m) {
  C = m.c; DRV = m.drv; wBroke = m.wb; E = m.eng; if (m.hz) setHz(m.hz); FRIC = true;
  if (con) { try { phys.RemoveStepListener(vlst); phys.RemoveConstraint(con); } catch (e) { postMessage({ t: 'err', m: String(e) }); } }
  buildVehicle();
}
function setHz(h) { FD = 1 / h; MAXS = Math.ceil(.033 / FD); }

// ---------------------------------------------------------------- driving
function wheelRpm() { let t = 0, n = 0; try { for (const i of (DRV.awd ? [0, 1, 2, 3] : [2, 3])) { t += Math.abs(con.GetWheel(i).GetAngularVelocity()); n++; } } catch (e) { return 0; } return t / n * 9.549; }
function autoGear(rpm, thr, brk, g) {
  if (shT > 0 || gHold > 0) return g; const t = Math.abs(thr), up = lerp(2600, 4600, t), dn = lerp(1050, 1500, t) + (brk ? 500 : 0);
  if (g < 5 && rpm > up && rpm * GR[g + 1] / GR[g] > 1500) { gHold = .7; return g + 1; }
  if (g > 1 && (rpm < dn || (t > .85 && rpm < 2600)) && rpm * GR[g - 1] / GR[g] < 5000) { gHold = .5; return g - 1; }
  return g;
}
function engineMgmt(rpm, live) {
  const blocked = !!IN.blocked, ign = !!IN.ign;
  if (eng.run) { if (!ign || blocked) eng.run = false; else if (rpm < E.stall) { eng.st += FD; if (eng.st > .3) { eng.run = false; if (live) evs.push('stall'); } } else eng.st = 0; }
  else if (ign && !blocked && live) { eng.cr += FD; try { ctrl.GetEngine().SetCurrentRPM(Math.max(rpm, E.startRpm)); } catch (e) { } if (eng.cr > .7) { eng.run = true; eng.cr = 0; eng.st = 0; } } else eng.cr = 0;
  return eng.run;
}
function step() {
  const live = !!IN.live, q = body.GetRotation(), bq = { x: q.GetX(), y: q.GetY(), z: q.GetZ(), w: q.GetW() }, f = rotv(bq, 0, 0, 1), v0 = body.GetLinearVelocity(), ax = v0.GetX(), ay = v0.GetY(), az = v0.GetZ();
  const spd = Math.hypot(ax, ay, az); let fw = 0, br = 0;
  if (live) { br = IN.brk; thrP = (IN.thrA || IN.thr <= thrP) ? IN.thr : Math.min(IN.thr, thrP + THR_RISE * FD); fw = thrP > .02 ? (IN.gearSel < 0 ? -1 : 1) * thrP : 0; } else thrP = 0;
  const rpm = ctrl.GetEngine().GetCurrentRPM(), run = engineMgmt(rpm, live), idleT = run ? clamp(.07 + (E.idle - rpm) * .0014, 0, .45) : 0;
  fwE = run ? (Math.abs(fw) > idleT ? fw : (IN.gearSel < 0 ? -idleT : idleT)) : 0;
  if (IN.gearSel === 1) fg = autoGear(rpm, fw, br, fg); else fg = 1;
  const cmd = IN.gearSel < 0 ? -1 : IN.gearSel === 0 ? 0 : fg; if (cmd !== curG) { curG = cmd; shT = .2; } shT -= FD; gHold -= FD; if (!(stepN & 3)) wrC = wheelRpm();
  const wi = wrC * (curG > 0 ? GR[curG] : 2.9) * 3.7; let cl = 1;
  if (curG !== 0) { if (Math.abs(fw) > .02) cl = lerp(.2, 1, clamp((wi - 900) / 1200, 0, 1)); else if (wi > 1050) cl = .35; else cl = (spd < 1.3 && !br) ? .02 : 0; }
  try { ctrl.GetTransmission().Set(curG, shT > 0 ? 0 : IN.clutchF * cl); } catch (e) { }
  const tgt = live ? IN.steer : 0; steer = lerp(steer, tgt, 1 - Math.exp(-FD * (IN.analog ? 22 : (tgt ? 7 : 11))));
  const jin = steer / (1 + spd / 20) * steerSign;
  ctrl.SetDriverInput(fwE * IN.pf, clamp(jin + IN.sb, -1, 1), br * IN.bk, live && IN.hand ? 1 : 0);
  if (IN.rollK > 0 && spd > .3) { const m = IN.rollK * 15680 * Math.min(1, spd / 1.5) / spd; FV.Set(-ax * m, 0, -az * m); bi.AddForce(body.GetID(), FV); }
  bi.ActivateBody(body.GetID()); ji.Step(FD, 1); simT += FD; stepN++;
  if (live && !calLock && spd > 5 && Math.abs(jin) > .3) { cal += body.GetAngularVelocity().GetY() * jin * FD; if (Math.abs(cal) > .01) { steerSign = cal > 0 ? -1 : 1; calLock = true; } }
  const v1 = body.GetLinearVelocity(), dx = v1.GetX() - ax, dz = v1.GetZ() - az, hm = Math.hypot(dx, dz); cd -= FD;
  if (live && simT - lastHitT > .08 && hm > .9) synth.push([dx, v1.GetY() - ay, dz, hm]);   // safety net if a hit slipped past the contact listener
  vyBuf[stepN & 31] = v1.GetY(); let vmin = 1e9; for (let i = 0; i < 32; i++) vmin = Math.min(vmin, vyBuf[i]); const land = v1.GetY() - vmin;
  if (live && cd <= 0 && land > 3) { cd = .3; lands.push(land); }
}

// ---------------------------------------------------------------- snapshots
let lastPost = 0;
function snap(stepsDone) {
  if (!world || !con) return;
  const p = body.GetPosition(), q = body.GetRotation(), v = body.GetLinearVelocity(), w = body.GetAngularVelocity(), wh = new Float64Array(36);
  for (let i = 0; i < 4; i++) {
    const t = con.GetWheelWorldTransform(i, RTV, UPV), tr = t.GetTranslation(), qq = t.GetQuaternion(), W = con.GetWheel(i), o = i * 9;
    wh[o] = tr.GetX(); wh[o + 1] = tr.GetY(); wh[o + 2] = tr.GetZ(); wh[o + 3] = qq.GetX(); wh[o + 4] = qq.GetY(); wh[o + 5] = qq.GetZ(); wh[o + 6] = qq.GetW(); wh[o + 7] = W.GetAngularVelocity(); wh[o + 8] = W.HasContact() ? 1 : 0;
  }
  const db = new Float64Array(deb.size * 8); let o = 0;
  for (const [id, b] of deb) { const pp = b.GetPosition(), qq = b.GetRotation(); db[o++] = id; db[o++] = pp.GetX(); db[o++] = pp.GetY(); db[o++] = pp.GetZ(); db[o++] = qq.GetX(); db[o++] = qq.GetY(); db[o++] = qq.GetZ(); db[o++] = qq.GetW(); }
  postMessage({
    t: 'snap', p: [p.GetX(), p.GetY(), p.GetZ()], q: [q.GetX(), q.GetY(), q.GetZ(), q.GetW()], v: [v.GetX(), v.GetY(), v.GetZ()], w: [w.GetX(), w.GetY(), w.GetZ()], wh,
    rpm: ctrl.GetEngine().GetCurrentRPM(), gear: ctrl.GetTransmission().GetCurrentGear(), run: eng.run ? 1 : 0, fwE, steer, curG, steerSign, simT, deb: db,
    hits: hits.splice(0), lands: lands.splice(0), synth: synth.splice(0), ev: evs.splice(0), steps: !!stepsDone
  }, [wh.buffer, db.buffer]);
  lastPost = performance.now();
}

// ---------------------------------------------------------------- commands
function mkDeb(m) {
  let sh;
  try { const hs = new J.ConvexHullShapeSettings(), p = m.pts; for (let i = 0; i < p.length; i += 3) hs.mPoints.push_back(new J.Vec3(p[i], p[i + 1], p[i + 2])); const r = hs.Create(); if (!r.HasError()) sh = r.Get(); } catch (e) { }
  if (!sh) sh = new J.BoxShapeSettings(new J.Vec3(m.half[0], m.half[1], m.half[2]), .01).Create().Get();
  const bcs = new J.BodyCreationSettings(sh, new J.RVec3(m.pos[0], m.pos[1], m.pos[2]), new J.Quat(m.quat[0], m.quat[1], m.quat[2], m.quat[3]), J.EMotionType_Dynamic, 2);
  bcs.mOverrideMassProperties = J.EOverrideMassProperties_CalculateInertia; bcs.mMassPropertiesOverride.mMass = m.mass;
  const b = bi.CreateBody(bcs); bi.AddBody(b.GetID(), J.EActivation_Activate); bi.SetLinearVelocity(b.GetID(), new J.Vec3(m.vel[0], m.vel[1], m.vel[2])); deb.set(m.id, b);
}
function teleport(m) {
  const id = body.GetID(); bi.SetPosition(id, new J.RVec3(m.x, m.y, m.z), J.EActivation_Activate); bi.SetRotation(id, new J.Quat(0, Math.sin(m.yaw / 2), 0, Math.cos(m.yaw / 2)), J.EActivation_Activate);
  bi.SetLinearVelocity(id, new J.Vec3(m.vx || 0, m.vy || 0, m.vz || 0)); bi.SetAngularVelocity(id, new J.Vec3(0, 0, 0));
  thrP = 0; steer = 0; fg = 1; curG = 0; shT = 0; vyBuf.fill(0); hits.length = 0; synth.length = 0; lands.length = 0;
}
async function handle(m) {
  switch (m.t) {
    case 'load': J = await loadJ(m.urls); postMessage({ t: 'loaded' }); break;
    case 'init': initWorld(m); rebuildVehicle(m.veh); acc = 0; snap(); postMessage({ t: 'ready' }); break;
    case 'veh': if (world) rebuildVehicle(m); break;
    case 'in': Object.assign(IN, m.v); ts = clamp(m.ts || 1, .05, 1); paused = !!m.paused; break;
    case 'hz': setHz(m.hz); break;
    case 'tp': if (world) { teleport(m); snap(); } break;
    case 'steps': if (world) { for (let i = 0; i < m.n; i++) step(); snap(true); } break;
    case 'shape': if (world) { try { bi.SetShape(body.GetID(), mkShape(m.e), false, J.EActivation_Activate); } catch (e) { } } break;
    case 'nudge': if (world) { const p = body.GetPosition(); bi.SetPosition(body.GetID(), new J.RVec3(p.GetX() + m.x, p.GetY(), p.GetZ() + m.z), J.EActivation_Activate); } break;
    case 'deb': if (world) mkDeb(m); break;
    case 'rmdeb': { const b = deb.get(m.id); if (b) { try { bi.RemoveBody(b.GetID()); bi.DestroyBody(b.GetID()); } catch (e) { } deb.delete(m.id); } break; }
    case 'wf': if (con) { try { con.GetWheel(m.i).GetSettings().mSuspensionSpring.mFrequency = m.f; } catch (e) { } } break;
    case 'mu': if (con && FRIC) { try { setFric(J.castObject(con.GetWheel(m.i).GetSettings(), J.WheelSettingsWV), m.mu, m.i >= 2); } catch (e) { FRIC = false; } } break;
  }
}
let chain = Promise.resolve();
onmessage = e => { chain = chain.then(() => handle(e.data)).catch(err => postMessage({ t: 'err', m: String((err && err.stack) || err) })); };

// fixed-step loop, independent of the page's frame rate
let lastT = performance.now();
setInterval(() => {
  const now = performance.now(), dt = Math.min(.05, (now - lastT) / 1000); lastT = now;
  if (!world || !con) return;
  if (!paused) {
    acc += dt * ts; let n = 0;
    try { while (acc >= FD && n < MAXS) { step(); acc -= FD; n++; } } catch (e) { postMessage({ t: 'err', m: 'step: ' + ((e && e.stack) || e) }); paused = true; }
    if (n === MAXS) acc = 0;
    if (now - lastPost >= 8) snap();
  } else if (now - lastPost >= 100) snap();
}, 3);
