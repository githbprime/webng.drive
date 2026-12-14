/* WebNG vehicle layer on top of the JBeam solver (assets/jbeam.js).
   Wheels are two hub nodes each (the axle line) plus a spin state; the tyre is a ring of radial probes against terrain and statics,
   with a combined-slip friction model solved implicitly against the wheel spin, a stick anchor for standstill, anti-roll bars,
   open/limited/locked differentials, an auto gearbox, brakes and a hydro steering rack.
   The engine sits behind a small interface (class SimpleEngine below). The engine-sim port replaces it by providing the same members:
     rpm, omega (rad/s), run, J (kg m2), prepare(dt, inp) -> sets tFree, advance(dt, loadTorque)  */
(function (root, factory) { if (typeof module === 'object' && module.exports) module.exports = factory(typeof require === 'function' ? require('./jbeam.js') : root.JB); else root.WNGVehicle = factory(root.JB); })(typeof self !== 'undefined' ? self : this, function (JB) {
'use strict';
const clamp = (x, a, b) => x < a ? a : x > b ? b : x, lerp = (a, b, t) => a + (b - a) * t;
const GR = [0, 2.66, 1.78, 1.3, 1, .74], FINAL = 3.7, REV = 2.9;

/* ---- placeholder engine: torque table x throttle, friction, idle governor, starter, stall. Replace with the engine sim later. */
class SimpleEngine {
  constructor(E, peak) { this.E = E; this.peak = peak; this.omega = 0; this.run = true; this.J = E.inertia; this.cr = 0; this.st = 0; this.tFree = 0; this.rpm = 0; this.thrEff = 0; this.events = []; }
  tq(r) { const T = this.E.tq; if (r <= T[0][0]) return T[0][1]; for (let i = 1; i < T.length; i++) if (r <= T[i][0]) { const a = T[i - 1], b = T[i]; return a[1] + (b[1] - a[1]) * (r - a[0]) / (b[0] - a[0]); } return T[T.length - 1][1]; }
  prepare(dt, inp) {
    const E = this.E, rpm = this.omega * 9.549; this.rpm = rpm;
    if (this.run) { if (!inp.ign || inp.blocked) this.run = false; else if (rpm < E.stall) { this.st += dt; if (this.st > .3) { this.run = false; this.events.push('stall'); } } else this.st = 0; }
    else if (inp.ign && !inp.blocked && inp.live) { this.cr += dt; this.omega = Math.max(this.omega, E.startRpm / 9.549); if (this.cr > .7) { this.run = true; this.cr = 0; this.st = 0; } } else this.cr = 0;
    const idleT = this.run ? clamp(.07 + (E.idle - rpm) * .0014, 0, .45) : 0;
    this.thrEff = this.run ? Math.max(inp.thr, idleT) : 0;
    if (rpm > E.redline) this.cut = true; else if (rpm < E.redline - 180) this.cut = false;   // rev limiter: fuel cut
    const gas = this.run && !this.cut ? this.peak * E.torqueScale * this.tq(rpm) * this.thrEff * inp.pf : 0;
    const fric = 9 + .035 * this.omega + (1 - this.thrEff) * (14 + .03 * this.omega) * (this.run ? 1 : 1.6);
    this.tFree = gas - fric * Math.sign(this.omega || 1) * Math.min(1, this.omega * 4);
    this.rpm = rpm; this.thrOut = this.run ? Math.max(inp.thr, idleT) : 0;
  }
  advance(dt, load) { this.omega = Math.max(0, this.omega + (this.tFree - load) / this.J * dt); this.rpm = this.omega * 9.549; }
  reset() { this.cut = false; this.omega = 0; this.run = true; this.cr = 0; this.st = 0; this.events.length = 0; }
  setRpm(r) { this.omega = r / 9.549; }
}

class Vehicle {
  constructor(C, world, cfg) {
    this.C = C; this.cfg = cfg; this.soft = new JB.Soft(C, world); this.world = world;
    this.R = cfg.vars && cfg.vars.tr !== undefined ? cfg.vars.tr : C.vars.tr;
    this.engine = cfg.engine || new SimpleEngine(cfg.eng, cfg.tq || 430);
    this.IN = { live: 0, thr: 0, thrA: 0, brk: 0, hand: 0, steer: 0, analog: 0, gearSel: 0, ign: 1, blocked: 0, pf: 1, bk: 1, clutchF: 1 };
    this.drv = { awd: cfg.awd || 0, lock: cfg.lock || 0 };
    this.mu = cfg.mu || 1; this.W = C.wheels.map(w => ({ om: 0, spin: 0, fz: 0, contact: 0, mu: 1, roll: 0, ax: 0, ay: 0, az: 0, anch: 0, fx: 0, fy: 0, m12: C.mass[w.n1] + C.mass[w.n2], I: w.inertia * (this.R / .385) ** 2 }));
    this.thrP = 0; this.steer = 0; this.curG = 0; this.fg = 1; this.shT = 0; this.gHold = 0; this.fwE = 0; this.stepN = 0; this.simT = 0;
    this.hydL = C.hydNames.indexOf('steerL'); this.hydR = C.hydNames.indexOf('steerR'); this.lands = []; this.vyBuf = new Float64Array(32); this.comVy = 0; this.cntAbs = 0;
    this.n = [0, 1, 0]; this.p3 = [0, 0, 0]; this.nf = [1]; this.arbInfo = C.arb.map(a => ({ a: a.a, b: a.b, k: a.k }));
    this.spd = 0; this.wheelQ = new Float64Array(36);
    this.soft.extra = dt => this.forces(dt);
  }
  setMu(i, mu, roll) { this.W[i].mu = mu; this.W[i].roll = roll; }
  reset(x, y, z, yaw) { this.soft.reset(x, y, z, yaw); this.W.forEach(w => { w.om = 0; w.fz = 0; w.contact = 0; w.anch = 0; }); this.thrP = 0; this.steer = 0; this.curG = 0; this.fg = 1; this.shT = 0; this.engine.reset(); this.lands.length = 0; this.vyBuf.fill(0); }
  /* put the truck upright where it stands, keeping the damage */
  upright(dy) {
    const s = this.soft, C = this.C, q = s.q, yaw = Math.atan2(2 * (q[0] * q[2] + q[3] * q[1]), 1 - 2 * (q[0] * q[0] + q[1] * q[1])), R0 = s.R, c = s.com;
    const cy = Math.cos(yaw), sy = Math.sin(yaw), R1 = [cy, 0, sy, 0, 1, 0, -sy, 0, cy], x = s.x, nc = [c[0], c[1] + dy, c[2]];
    for (let i = 0; i < C.nn; i++) { const px = x[i * 3] - c[0], py = x[i * 3 + 1] - c[1], pz = x[i * 3 + 2] - c[2];
      const lx = R0[0] * px + R0[3] * py + R0[6] * pz, ly = R0[1] * px + R0[4] * py + R0[7] * pz, lz = R0[2] * px + R0[5] * py + R0[8] * pz;   // R^T p
      x[i * 3] = nc[0] + R1[0] * lx + R1[1] * ly + R1[2] * lz; x[i * 3 + 1] = nc[1] + R1[3] * lx + R1[4] * ly + R1[5] * lz; x[i * 3 + 2] = nc[2] + R1[6] * lx + R1[7] * ly + R1[8] * lz; }
    s.v.fill(0); s.q = [0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2)]; s.fit(); this.W.forEach(w => { w.om = 0; w.anch = 0; });
  }
  step(dt) { this.soft.step(dt); this.stepN++; this.simT += dt; if (!(this.stepN & 1)) this.soft.fit(); if (!(this.stepN & 3)) { const s = this.soft, ci = s.coreIdx; let vy = 0; for (let k = 0; k < ci.length; k += 3) vy += s.v[ci[k] * 3 + 1]; this.comVy = vy / Math.ceil(ci.length / 3); } }

  /* ------------------------------------------------------------ per-step forces (called by the solver after the beams) */
  forces(dt) {
    const s = this.soft, C = this.C, x = s.x, v = s.v, f = s.f, IN = this.IN, live = !!IN.live, W = this.W, Cw = C.wheels, R = this.R, eng = this.engine, R_ = s.R;
    const upx = R_[1], upy = R_[4], upz = R_[7];
    // --- input shaping
    let spd = 0; { const k = s.coreIdx[0] * 3; spd = Math.hypot(v[k], v[k + 1], v[k + 2]); } this.spd = spd;
    if (live) this.thrP = (IN.thrA || IN.thr <= this.thrP) ? IN.thr : Math.min(IN.thr, this.thrP + 2.5 * dt); else this.thrP = 0;
    const fw = this.thrP > .02 ? (IN.gearSel < 0 ? -1 : 1) * this.thrP : 0, br = live ? IN.brk : 0;
    const tgt = live ? IN.steer : 0; this.steer = lerp(this.steer, tgt, 1 - Math.exp(-dt * (IN.analog ? 22 : (tgt ? 7 : 11))));
    const su = this.steer / (1 + spd / 20); if (this.hydL >= 0) { s.hyd[this.hydL] = su; s.hyd[this.hydR] = -su; }
    // --- engine and gearbox
    eng.prepare(dt, { thr: Math.abs(fw), ign: !!IN.ign, blocked: !!IN.blocked, live, pf: IN.pf });
    const rpm = eng.rpm; this.fwE = eng.run ? (Math.abs(fw) > 0 ? fw : 0) : 0;
    let wrpm = 0, nd = 0; for (let i = 0; i < 4; i++) if (Cw[i].drive || (this.drv.awd)) { wrpm += Math.abs(W[i].om); nd++; } wrpm = nd ? wrpm / nd * 9.549 : 0;
    if (IN.gearSel === 1) this.fg = this.autoGear(rpm, fw, br, this.fg); else this.fg = 1;
    const cmd = IN.gearSel < 0 ? -1 : IN.gearSel === 0 ? 0 : this.fg; if (cmd !== this.curG) { this.curG = cmd; this.shT = .2; } this.shT -= dt; this.gHold -= dt;
    const curG = this.curG, ratio = curG > 0 ? GR[curG] * FINAL : curG < 0 ? -REV * FINAL : 0, wi = wrpm * Math.abs(ratio); let cl = 1;
    if (curG !== 0) { if (Math.abs(fw) > .02) cl = lerp(.12, 1, clamp((wi - 900) / 1500, 0, 1)); else if (wi > 1050) cl = .35; else cl = (spd < 1.3 && !br) ? .02 : 0; }
    // --- driven-wheel speed seen by the engine
    let sw = 0, sI = 0, cnt = 0; for (let i = 0; i < 4; i++) if (Cw[i].drive || this.drv.awd) { sw += W[i].om; sI += W[i].I; cnt++; } const wAvg = cnt ? sw / cnt : 0;
    const win = wAvg * ratio, Jr = ratio ? (sI + .15 * ratio * ratio) / (ratio * ratio) : 1e9;
    let Tc = 0;
    if (ratio !== 0 && this.shT <= 0) { const Kc = 1 / (dt * (1 / eng.J + 1 / Jr)), Ke = Math.min(cl * IN.clutchF * 34 * clamp((eng.omega - 110) / 160, .04, 1), Kc), pred = eng.omega + eng.tFree / eng.J * dt; Tc = clamp(Ke * (pred - win), -1100, 1100); }   // viscous clutch like a torque converter: torque = strength x slip, strength scaled by cl
    eng.advance(dt, Tc);
    let Twheel = Tc * ratio * (Tc * ratio > 0 ? .93 : 1 / .93);
    // --- per-wheel torque split
    const T = [0, 0, 0, 0], nF = this.drv.awd ? .45 : 0, share = [nF / 2, nF / 2, (1 - nF) / 2, (1 - nF) / 2];
    for (let i = 0; i < 4; i++) T[i] = Twheel * share[i];
    const lockR = this.drv.lock >= 1, lockA = this.drv.lock >= 2;
    const cpl = (a, b, tl) => { const d = W[a].om - W[b].om, kd = W[a].I / (2 * dt) * .9, t = clamp(kd * d, -tl, tl); T[a] -= t; T[b] += t; };
    cpl(2, 3, lockR ? 4000 : 60); if (this.drv.awd) { cpl(0, 1, lockA ? 4000 : 60); const df = (W[0].om + W[1].om) / 2 - (W[2].om + W[3].om) / 2, tc = clamp(W[0].I / dt * .45 * df, -(lockA ? 5000 : 150), lockA ? 5000 : 150); T[0] -= tc / 2; T[1] -= tc / 2; T[2] += tc / 2; T[3] += tc / 2; }
    // --- wheels
    for (let i = 0; i < 4; i++) this.wheel(i, dt, T[i], br, live ? IN.hand : 0, upx, upy, upz);
    // --- anti-roll bars: resist the left/right difference of suspension compression
    for (const ab of this.arbInfo) { if (ab.a < 0 || ab.b < 0) continue; const A = Cw[ab.a], Bw = Cw[ab.b]; if (A.top < 0 || Bw.top < 0) continue;
      const ha = A.n1 * 3, hb = Bw.n1 * 3, ma = A.top * 3, mb = Bw.top * 3;
      const ca = upx * (x[ma] - x[ha]) + upy * (x[ma + 1] - x[ha + 1]) + upz * (x[ma + 2] - x[ha + 2]), cb = upx * (x[mb] - x[hb]) + upy * (x[mb + 1] - x[hb + 1]) + upz * (x[mb + 2] - x[hb + 2]);
      const F = clamp(ab.k * (cb - ca), -9000, 9000);   // > 0 when the A side is compressed more
      f[ha] -= upx * F; f[ha + 1] -= upy * F; f[ha + 2] -= upz * F; f[ma] += upx * F; f[ma + 1] += upy * F; f[ma + 2] += upz * F;
      f[hb] += upx * F; f[hb + 1] += upy * F; f[hb + 2] += upz * F; f[mb] -= upx * F; f[mb + 1] -= upy * F; f[mb + 2] -= upz * F; }
    // landings (for sound and rumble)
    this.vyBuf[this.stepN & 31] = this.comVy; if (live && !(this.stepN & 7)) { let mn = 1e9; for (let i = 0; i < 32; i++) mn = Math.min(mn, this.vyBuf[i]); const land = this.comVy - mn; if (land > 3 && this.simT - (this.lastLand || -9) > .3) { this.lastLand = this.simT; this.lands.push(land); } }
  }
  autoGear(rpm, thr, brk, g) {
    if (this.shT > 0 || this.gHold > 0) return g; const t = Math.abs(thr), up = lerp(2600, 4600, t), dn = lerp(1050, 1500, t) + (brk ? 500 : 0);
    if (g < 5 && rpm > up && rpm * GR[g + 1] / GR[g] > 1500) { this.gHold = .7; return g + 1; }
    if (g > 1 && (rpm < dn || (t > .85 && rpm < 2600)) && rpm * GR[g - 1] / GR[g] < 5000) { this.gHold = .5; return g - 1; }
    return g;
  }
  /* one wheel: tyre probes, normal load, friction, spin update, forces on the two hub nodes */
  wheel(i, dt, Tdrive, brake, hand, ux, uy, uz) {
    const s = this.soft, C = this.C, x = s.x, v = s.v, f = s.f, w = C.wheels[i], S = this.W[i], R = this.R, a3 = w.n1 * 3, b3 = w.n2 * 3, wd = this.world;
    const cx = (x[a3] + x[b3]) / 2, cy = (x[a3 + 1] + x[b3 + 1]) / 2, cz = (x[a3 + 2] + x[b3 + 2]) / 2;
    let ax = (x[b3] - x[a3]) * w.side, ay = (x[b3 + 1] - x[a3 + 1]) * w.side, az = (x[b3 + 2] - x[a3 + 2]) * w.side; const al = Math.sqrt(ax * ax + ay * ay + az * az) || 1; ax /= al; ay /= al; az /= al;
    // wheel plane axes: Z (heading) = a x up, Y = Z x a
    let zx = ay * uz - az * uy, zy = az * ux - ax * uz, zz = ax * uy - ay * ux; const zl = Math.sqrt(zx * zx + zy * zy + zz * zz) || 1; zx /= zl; zy /= zl; zz /= zl;
    const yx = zy * az - zz * ay, yy = zz * ax - zx * az, yz = zx * ay - zy * ax;
    S.cx = cx; S.cy = cy; S.cz = cz; S.ax = ax; S.ay = ay; S.az = az; S.zx = zx; S.zy = zy; S.zz = zz; S.yx = yx; S.yy = yy; S.yz = yz;
    const n3 = this.n, h0 = wd.hn(cx, cz, n3), cl = wd.cellOf(cx, cz);
    let sumD = 0, maxD = 0, nx = 0, ny = 0, nz = 0, px = 0, py = 0, pz = 0, fr = 1;
    if (cy - h0 < R + .35 || cl) {
      // bottom fan anchored to the ground normal, plus a coarse ring for walls and kerbs
      const dnx = -(n3[0] - (n3[0] * ax + n3[1] * ay + n3[2] * az) * ax), dny = -(n3[1] - (n3[0] * ax + n3[1] * ay + n3[2] * az) * ay), dnz = -(n3[2] - (n3[0] * ax + n3[1] * ay + n3[2] * az) * az);
      const dl = Math.sqrt(dnx * dnx + dny * dny + dnz * dnz) || 1, th0 = Math.atan2(((dnx * yx + dny * yy + dnz * yz)), ((dnx * zx + dny * zy + dnz * zz))) ;   // angle of "down" in the (Z,Y) plane
      const out = this.p3, frb = this.nf, hw = w.width * .36, nS = cl ? 19 : 7;
      for (let k = 0; k < nS; k++) {
        const th = k < 7 ? th0 + (k - 3) * .175 : th0 + (k - 7) * (Math.PI * 2 / 12), cs = Math.cos(th), sn = Math.sin(th);
        for (let r = -1; r <= 1; r++) { const l = r * hw, rx = cs * zx + sn * yx, ry = cs * zy + sn * yy, rz = cs * zz + sn * yz;
          const qx = cx + R * rx + l * ax, qy = cy + R * ry + l * ay, qz = cz + R * rz + l * az, d = wd.probe(qx, qy, qz, out, frb);
          if (d > 0) { sumD += d; if (d > maxD) maxD = d; nx += d * out[0]; ny += d * out[1]; nz += d * out[2]; px += d * (qx + out[0] * d); py += d * (qy + out[1] * d); pz += d * (qz + out[2] * d); fr = frb[0]; } }
      }
    }
    const t0 = w.radius === undefined ? 0 : 0; let Fz = 0, Fxs = 0, Fys = 0;
    if (maxD > 0 && sumD > 0) {
      const nl = Math.sqrt(nx * nx + ny * ny + nz * nz) || 1; nx /= nl; ny /= nl; nz /= nl; px /= sumD; py /= sumD; pz /= sumD;
      // hub velocity at the patch, weighted between the two hub nodes
      const dx = x[b3] - x[a3], dy = x[b3 + 1] - x[a3 + 1], dz = x[b3 + 2] - x[a3 + 2], t = clamp(((px - x[a3]) * dx + (py - x[a3 + 1]) * dy + (pz - x[a3 + 2]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
      const vx = lerp(v[a3], v[b3], t), vy = lerp(v[a3 + 1], v[b3 + 1], t), vz = lerp(v[a3 + 2], v[b3 + 2], t), vn = vx * nx + vy * ny + vz * nz;
      Fz = Math.max(0, 250e3 * maxD - 2600 * vn); if (Fz > 40e3) Fz = 40e3;
      // contact axes
      let lx = ay * nz - az * ny, ly = az * nx - ax * nz, lz = ax * ny - ay * nx; const ll = Math.sqrt(lx * lx + ly * ly + lz * lz) || 1; lx /= ll; ly /= ll; lz /= ll;
      const mx = ny * lz - nz * ly, my = nz * lx - nx * lz, mz = nx * ly - ny * lx;
      const vlong = vx * lx + vy * ly + vz * lz, vlat = vx * mx + vy * my + vz * mz, mu = this.mu * S.mu * Math.min(1.1, fr), m12 = S.m12, Rw = R, I = S.I;
      // slip
      const svx = vlong - S.om * Rw, vref = Math.max(Math.abs(vlong), 1.5), sx = svx / (.14 * vref), sy = vlat / (.16 * vref), sg = Math.sqrt(sx * sx + sy * sy);
      const fcur = sg < 1e-6 ? 1.732 * 1.5 : Math.sin(1.5 * Math.atan(1.732 * sg)) / sg;   // force fraction per unit normalised slip
      const svm = Math.sqrt(svx * svx + vlat * vlat) + 1e-9; let Cs = sg < 1e-6 ? mu * Fz * 1.732 * 1.5 / (.14 * vref) : mu * Fz * Math.sin(1.5 * Math.atan(1.732 * sg)) / svm;
      Cs = Math.min(Cs, .4 * m12 / dt);
      // wheel spin, implicit against the slip force
      let T = Tdrive - ((.012 + S.roll) * Fz * Rw) * Math.tanh(S.om * .8);
      let om = (I * S.om / dt + T + Rw * Cs * vlong) / (I / dt + Rw * Rw * Cs);
      const Tb = (brake * 2600 * w.brake + hand * 4200 * w.hand) * this.IN.bk;
      if (Tb > 0) { const dw = Tb * dt / I; if (Math.abs(om) <= dw) om = 0; else om -= Math.sign(om) * dw; }
      S.om = om; let fx = -Cs * (vlong - om * Rw), fy = -Cs * vlat;
      // stick anchor: a braked, nearly stopped wheel holds with a spring instead of creeping
      if (Math.abs(om) < .25 && Math.abs(vlong) < .7 && Math.abs(vlat) < .7 && Tb > 0) {
        if (!S.anch) { S.anch = 1; S.qx = px; S.qy = py; S.qz = pz; }
        const ex = px - S.qx, ey = py - S.qy, ez = pz - S.qz, en = ex * nx + ey * ny + ez * nz, ex_ = ex - en * nx, ey_ = ey - en * ny, ez_ = ez - en * nz;
        const kx = 1.6e6 * (Fz / 4000 + .2), gx = -kx * (ex_ * lx + ey_ * ly + ez_ * lz) - 900 * vlong, gy = -kx * (ex_ * mx + ey_ * my + ez_ * mz) - 900 * vlat, gm = Math.sqrt(gx * gx + gy * gy), lim = mu * Fz * .95;
        if (gm > lim) { const sc = lim / gm; S.qx += (ex_ * (1 - sc)); S.qy += (ey_ * (1 - sc)); S.qz += (ez_ * (1 - sc)); fx = gx * sc; fy = gy * sc; } else { fx = Math.min(gx, 0) === gx || true ? gx : 0; fy = gy; }
        fx = clamp(fx, -.5 * m12 / dt * Math.abs(vlong) - 4000, .5 * m12 / dt * Math.abs(vlong) + 4000);
      } else S.anch = 0;
      const fm = Math.sqrt(fx * fx + fy * fy), lim2 = mu * Fz; if (fm > lim2 && fm > 0) { fx *= lim2 / fm; fy *= lim2 / fm; }
      S.fx = fx; S.fy = fy;
      const Fx = nx * Fz + lx * fx + mx * fy, Fy = ny * Fz + ly * fx + my * fy, Fzz = nz * Fz + lz * fx + mz * fy;
      S.Fw0 = Fx; S.Fw1 = Fy; S.Fw2 = Fzz; S.nn = nx; S.nm = ny; S.nz_ = nz;
      f[a3] += (1 - t) * Fx; f[a3 + 1] += (1 - t) * Fy; f[a3 + 2] += (1 - t) * Fzz; f[b3] += t * Fx; f[b3 + 1] += t * Fy; f[b3 + 2] += t * Fzz;
      // the wheel carries a share of the ground's reaction as damping into the body through the hubs only (no extra node load)
      S.contact = 1; S.fz = Fz;
    } else {
      S.contact = 0; S.fz = 0; S.anch = 0; let T = Tdrive - .02 * S.om; let om = S.om + T / S.I * dt;
      const Tb = (brake * 2600 * w.brake + hand * 4200 * w.hand) * this.IN.bk; if (Tb > 0) { const dw = Tb * dt / S.I; om = Math.abs(om) <= dw ? 0 : om - Math.sign(om) * dw; } S.om = om;
    }
    S.spin += S.om * dt; if (S.spin > 6.2831853 * 50 || S.spin < -6.2831853 * 50) S.spin %= 6.2831853;
  }
  /* wheel world transforms for the renderer: pos(3), quat(4), omega, contact per wheel */
  wheelSnapshot(out) {
    for (let i = 0; i < 4; i++) { const S = this.W[i], o = i * 9, c = Math.cos(S.spin), sn = Math.sin(S.spin);
      const Yx = S.yx * c + S.zx * sn, Yy = S.yy * c + S.zy * sn, Yz = S.yz * c + S.zz * sn, Zx = -S.yx * sn + S.zx * c, Zy = -S.yy * sn + S.zy * c, Zz = -S.yz * sn + S.zz * c;
      const q = matQuat(S.ax, Yx, Zx, S.ay, Yy, Zy, S.az, Yz, Zz);   // columns X=a, Y, Z
      out[o] = S.cx; out[o + 1] = S.cy; out[o + 2] = S.cz; out[o + 3] = q[0]; out[o + 4] = q[1]; out[o + 5] = q[2]; out[o + 6] = q[3]; out[o + 7] = S.om; out[o + 8] = S.contact; }
  }
}
function matQuat(m00, m01, m02, m10, m11, m12, m20, m21, m22) {
  const tr = m00 + m11 + m22; let x, y, z, w;
  if (tr > 0) { const s = Math.sqrt(tr + 1) * 2; w = s / 4; x = (m21 - m12) / s; y = (m02 - m20) / s; z = (m10 - m01) / s; }
  else if (m00 > m11 && m00 > m22) { const s = Math.sqrt(1 + m00 - m11 - m22) * 2; w = (m21 - m12) / s; x = s / 4; y = (m01 + m10) / s; z = (m02 + m20) / s; }
  else if (m11 > m22) { const s = Math.sqrt(1 + m11 - m00 - m22) * 2; w = (m02 - m20) / s; x = (m01 + m10) / s; y = s / 4; z = (m12 + m21) / s; }
  else { const s = Math.sqrt(1 + m22 - m00 - m11) * 2; w = (m10 - m01) / s; x = (m02 + m20) / s; y = (m12 + m21) / s; z = s / 4; }
  return [x, y, z, w];
}
return { Vehicle, SimpleEngine, GR, FINAL, REV };
});
