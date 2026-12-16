/* WebNG JBeam extension (v5): node-vs-triangle SELF COLLISION for the JS solver, plus the WebAssembly solver binding.
   Load after jbeam.js (worker: importScripts('jbeam.js','jbeam-ext.js','vehicle.js')). Nothing in jbeam.js had to change:
   it wraps JB.compile (adds the exclusion table), adds Soft.selfCollide and replaces JB.Soft by a factory that returns the WASM solver when it is loaded. */
(function (root, factory) { if (typeof module === 'object' && module.exports) module.exports = factory(require('./jbeam.js')); else factory(root.JB); })(typeof self !== 'undefined' ? self : this, function (JB) {
'use strict';
const HS = 4096, CELL = .4, TH = .04, CLR = .16, MU = .25;
const SoftJS = JB.Soft, SP = SoftJS.prototype;

/* exclusion table: node i never collides with triangle t when i is a corner of t, a beam neighbour of a corner, or already within CLR of it in the rest pose
   (those pairs are structurally joined: door on its sill, panel on its mount). Everything else can collide, even inside one group (a hood folding onto itself). */
JB.selfPrep = function (C) {
  const nn = C.nn, nt = C.nt, rx = C.rx, sex = new Uint8Array(nn * nt), nb = Array.from({ length: nn }, () => new Set());
  for (let b = 0; b < C.nb; b++) { nb[C.ba[b]].add(C.bb[b]); nb[C.bb[b]].add(C.ba[b]); }
  const tri = new Float64Array(9), q = new Float64Array(3), w = new Float64Array(3);
  for (let t = 0; t < nt; t++) {
    const a = C.ta[t], b = C.tb[t], c = C.tc[t], V = [a, b, c];
    for (let k = 0; k < 9; k++) tri[k] = rx[V[(k / 3) | 0] * 3 + k % 3];
    for (let i = 0; i < nn; i++) {
      let ex = !C.col[i] || i === a || i === b || i === c || nb[a].has(i) || nb[b].has(i) || nb[c].has(i);
      if (!ex && JB.closestTri(rx[i * 3], rx[i * 3 + 1], rx[i * 3 + 2], tri, q, w) < CLR * CLR) ex = true;
      sex[i * nt + t] = ex ? 1 : 0;
    }
  }
  const sc = []; for (let i = 0; i < nn; i++) if (C.col[i]) sc.push(i);
  C.sex = sex; C.scol = Int32Array.from(sc); return C;
};
const _compile = JB.compile;
JB.compile = function (def, vars, opt) { const C = _compile.call(JB, def, vars, opt); if (!opt || opt.self !== false) JB.selfPrep(C); return C; };

SP.selfOn = true; SP.selfTh = TH;
/* two-body contact: node i against the triangle (a,b,c) at barycentric weights w; n points from the triangle to the node */
SP.contact2 = function (i, a, b, c, w0, w1, w2, nx, ny, nz, d) {
  const im = this.C.invm, v = this.v, x = this.x, ia = im[i], i0 = im[a], i1 = im[b], i2 = im[c];
  const inv = ia + w0 * w0 * i0 + w1 * w1 * i1 + w2 * w2 * i2; if (inv <= 0) return;
  const n3 = i * 3, a3 = a * 3, b3 = b * 3, c3 = c * 3, corr = Math.min(d, .1) * .5 / inv;
  x[n3] += nx * corr * ia; x[n3 + 1] += ny * corr * ia; x[n3 + 2] += nz * corr * ia;
  let k = corr * w0 * i0; x[a3] -= nx * k; x[a3 + 1] -= ny * k; x[a3 + 2] -= nz * k;
  k = corr * w1 * i1; x[b3] -= nx * k; x[b3 + 1] -= ny * k; x[b3 + 2] -= nz * k;
  k = corr * w2 * i2; x[c3] -= nx * k; x[c3 + 1] -= ny * k; x[c3 + 2] -= nz * k;
  const rx = v[n3] - (w0 * v[a3] + w1 * v[b3] + w2 * v[c3]), ry = v[n3 + 1] - (w0 * v[a3 + 1] + w1 * v[b3 + 1] + w2 * v[c3 + 1]), rz = v[n3 + 2] - (w0 * v[a3 + 2] + w1 * v[b3 + 2] + w2 * v[c3 + 2]);
  const vn = rx * nx + ry * ny + rz * nz; if (vn >= 0) return;
  const J = -vn / inv; let tx = rx - vn * nx, ty = ry - vn * ny, tz = rz - vn * nz; const vt = Math.sqrt(tx * tx + ty * ty + tz * tz);
  let jt = 0; if (vt > 1e-6) { jt = Math.min(MU * J, vt / inv); tx /= vt; ty /= vt; tz /= vt; }
  const px = nx * J - tx * jt, py = ny * J - ty * jt, pz = nz * J - tz * jt;
  v[n3] += px * ia; v[n3 + 1] += py * ia; v[n3 + 2] += pz * ia;
  k = w0 * i0; v[a3] -= px * k; v[a3 + 1] -= py * k; v[a3 + 2] -= pz * k;
  k = w1 * i1; v[b3] -= px * k; v[b3 + 1] -= py * k; v[b3 + 2] -= pz * k;
  k = w2 * i2; v[c3] -= px * k; v[c3 + 1] -= py * k; v[c3 + 2] -= pz * k;
};
SP.selfCollide = function () {
  const C = this.C, nt = C.nt; if (!nt || !C.sex) return;
  let s = this._sc; if (!s) { const cap = Math.max(1024, nt * 48); s = this._sc = { head: new Int32Array(HS), et: new Int32Array(cap), en: new Int32Array(cap), cap, bb: new Float64Array(nt * 6), stamp: new Int32Array(nt), mark: 0, tri: new Float64Array(9), q: new Float64Array(3), w: new Float64Array(3) }; }
  if (s.mark > 1e9) { s.stamp.fill(0); s.mark = 0; }
  const x = this.x, ta = C.ta, tb = C.tb, tc = C.tc, th = this.selfTh, inv = 1 / CELL, head = s.head, bb = s.bb, et = s.et, en = s.en, M = HS - 1;
  head.fill(-1); let ne = 0;
  for (let t = 0; t < nt; t++) {
    const a = ta[t] * 3, b = tb[t] * 3, c = tc[t] * 3, o = t * 6;
    const x0 = Math.min(x[a], x[b], x[c]) - th, x1 = Math.max(x[a], x[b], x[c]) + th, y0 = Math.min(x[a + 1], x[b + 1], x[c + 1]) - th, y1 = Math.max(x[a + 1], x[b + 1], x[c + 1]) + th, z0 = Math.min(x[a + 2], x[b + 2], x[c + 2]) - th, z1 = Math.max(x[a + 2], x[b + 2], x[c + 2]) + th;
    bb[o] = x0; bb[o + 1] = y0; bb[o + 2] = z0; bb[o + 3] = x1; bb[o + 4] = y1; bb[o + 5] = z1;
    const i0 = Math.floor(x0 * inv), i1 = Math.floor(x1 * inv), j0 = Math.floor(y0 * inv), j1 = Math.floor(y1 * inv), k0 = Math.floor(z0 * inv), k1 = Math.floor(z1 * inv);
    if ((i1 - i0 + 1) * (j1 - j0 + 1) * (k1 - k0 + 1) > 400) continue;   // a triangle stretched to pieces: leave it out
    for (let i = i0; i <= i1; i++) for (let j = j0; j <= j1; j++) for (let k = k0; k <= k1; k++) {
      if (ne >= s.cap) break; const h = (Math.imul(i, 73856093) ^ Math.imul(j, 19349663) ^ Math.imul(k, 83492791)) & M; et[ne] = t; en[ne] = head[h]; head[h] = ne++; }
  }
  const sex = C.sex, scol = C.scol, tri = s.tri, q = s.q, w = s.w, th2 = th * th, stamp = s.stamp;
  for (let u = 0; u < scol.length; u++) {
    const i = scol[u], k3 = i * 3, px = x[k3], py = x[k3 + 1], pz = x[k3 + 2], mk = ++s.mark;
    const h = (Math.imul(Math.floor(px * inv), 73856093) ^ Math.imul(Math.floor(py * inv), 19349663) ^ Math.imul(Math.floor(pz * inv), 83492791)) & M;
    for (let e = head[h]; e >= 0; e = en[e]) {
      const t = et[e]; if (stamp[t] === mk) continue; stamp[t] = mk;
      if (sex[i * nt + t]) continue;
      const o = t * 6; if (px < bb[o] || py < bb[o + 1] || pz < bb[o + 2] || px > bb[o + 3] || py > bb[o + 4] || pz > bb[o + 5]) continue;
      const a = ta[t], b = tb[t], c = tc[t], a3 = a * 3, b3 = b * 3, c3 = c * 3;
      tri[0] = x[a3]; tri[1] = x[a3 + 1]; tri[2] = x[a3 + 2]; tri[3] = x[b3]; tri[4] = x[b3 + 1]; tri[5] = x[b3 + 2]; tri[6] = x[c3]; tri[7] = x[c3 + 1]; tri[8] = x[c3 + 2];
      const d2 = JB.closestTri(px, py, pz, tri, q, w); if (d2 >= th2) continue;
      const d = Math.sqrt(d2); let nx, ny, nz;
      if (d > 1e-6) { nx = (px - q[0]) / d; ny = (py - q[1]) / d; nz = (pz - q[2]) / d; }
      else { const e0x = tri[3] - tri[0], e0y = tri[4] - tri[1], e0z = tri[5] - tri[2], e1x = tri[6] - tri[0], e1y = tri[7] - tri[1], e1z = tri[8] - tri[2]; nx = e0y * e1z - e0z * e1y; ny = e0z * e1x - e0x * e1z; nz = e0x * e1y - e0y * e1x; const l = Math.sqrt(nx * nx + ny * ny + nz * nz); if (l < 1e-12) continue; nx /= l; ny /= l; nz /= l; }
      this.contact2(i, a, b, c, w[0], w[1], w[2], nx, ny, nz, th - d);
    }
  }
};
const _collide = SP.collide;
SP.collide = function (dt) { _collide.call(this, dt); if (this.selfOn && this.C.sex) this.selfCollide(); };

/* ------------------------------------------------------------------ WebAssembly solver (assets/physics.wasm, built from assets/physics-rs) */
class WasmSoft extends SoftJS {
  constructor(C, world) {
    super(C, world);
    const E = JB.wasm, nn = C.nn, nb = C.nb, nt = C.nt, nh = Math.max(1, C.hydNames.length), S = world.S, VV = world.VV;
    this.E = E; E.wb_init(nn, nb, nt, S.length, VV, this.coreIdx.length, nh);
    const mem = () => E.memory.buffer, ptr = id => E.wb_ptr(id);
    const F64 = (id, n) => new Float64Array(mem(), ptr(id), n), I32 = (id, n) => new Int32Array(mem(), ptr(id), n), U8 = (id, n) => new Uint8Array(mem(), ptr(id), n), F32 = (id, n) => new Float32Array(mem(), ptr(id), n);
    F64(3, nn * 3).set(C.rx); F64(4, nn).set(C.mass); F64(5, nn).set(C.invm); U8(6, nn).set(C.col); F64(7, nn).set(C.rad);
    I32(8, nb).set(C.ba); I32(9, nb).set(C.bb); U8(10, nb).set(C.bt); F64(11, nb).set(C.bk); F64(12, nb).set(C.bc); F64(13, nb).set(C.bdef); F64(14, nb).set(C.bstr);
    F64(15, nb).set(C.blb); F64(16, nb).set(C.bsb); F64(17, nb).set(C.blk); F64(18, nb).set(C.bhiA); F64(19, nb).set(C.bloA); F64(20, nb).set(C.bl0); I32(23, nb).set(C.bhyd); F64(24, nb).set(C.bhr);
    I32(26, nt).set(C.ta); I32(27, nt).set(C.tb); I32(28, nt).set(C.tc); I32(29, this.coreIdx.length).set(this.coreIdx); U8(30, nn).set(this.gmask);
    if (C.sex) U8(31, nn * nt).set(C.sex); if (C.scol) I32(32, nn).set(C.scol);
    F32(33, VV * VV).set(world.h);
    const st = F64(34, Math.max(1, S.length) * 28);
    S.forEach((s, k) => { const o = k * 28; st[o] = s.t; st.set(s.c, o + 1); st.set(s.m, o + 4); if (s.t === 0) st.set(s.h, o + 13); else { st[o + 16] = s.r; st[o + 17] = s.hs; st.set(s.ax, o + 18); } st[o + 21] = s.fr; st.set(s.min, o + 22); st.set(s.max, o + 25); });
    E.wb_param(5, C.scol ? C.scol.length : 0); E.wb_param(6, world.N); E.wb_param(7, world.CS); E.wb_param(8, world.HALF); E.wb_param(9, CELL);
    E.wb_finish();   // may grow the memory: take the views only now
    this.x = F64(0, nn * 3); this.v = F64(1, nn * 3); this.f = F64(2, nn * 3); this.l0 = F64(21, nb); this.alive = U8(22, nb); this.hyd = F64(25, nh);
    this._hits = F64(35, 60 * 12); this._brk = I32(36, nb); this._cnt = I32(37, 8); this._dg = null; this._p = [NaN, NaN, NaN, NaN, NaN];
    this.reset(0, 0, 0, 0);
  }
  step(dt) {
    const E = this.E, cnt = this._cnt, p = this._p;
    if (this.gdamp !== p[0] || this.groundMu !== p[1] || this.cdn !== p[2] || +this.selfOn !== p[3] || this.selfTh !== p[4]) { p[0] = this.gdamp; p[1] = this.groundMu; p[2] = this.cdn; p[3] = +this.selfOn; p[4] = this.selfTh; E.wb_param(0, p[0]); E.wb_param(1, p[1]); E.wb_param(2, p[2]); E.wb_param(3, p[3]); E.wb_param(4, p[4]); }
    const dg = this.drag; if (dg !== this._dg) { this._dg = dg; if (dg) E.wb_drag(1, dg.i, dg.x, dg.y, dg.z, dg.k, dg.max); else E.wb_drag(0, 0, 0, 0, 0, 0, 0); }
    JB._wcur = this; try { E.wb_step(dt); } finally { JB._wcur = null; }
    if (cnt[0] | cnt[1]) {
      const H = this._hits; for (let k = 0; k < cnt[0] && this.hits.length < 60; k++) { const o = k * 12; this.hits.push({ x: H[o], y: H[o + 1], z: H[o + 2], nx: H[o + 3], ny: H[o + 4], nz: H[o + 5], vc: H[o + 6], vt: H[o + 7], pen: H[o + 8], J: H[o + 9], me: H[o + 10], add: H[o + 11] > .5 }); }
      for (let k = 0; k < cnt[1]; k++) this.broken.push(this._brk[k]);
      cnt[0] = 0; cnt[1] = 0;
    }
    this.simT += dt;
  }
}
JB.WasmSoft = WasmSoft; JB.SoftJS = SoftJS; JB.wasm = null; JB.wasmReady = false; JB.forceJS = false;
JB.Soft = function (C, world) { return (JB.wasmReady && !JB.forceJS) ? new WasmSoft(C, world) : new SoftJS(C, world); };
JB.Soft.prototype = SP;
/* bytes: ArrayBuffer of physics.wasm. Resolves true when the module is live, false (never throws) when it is not, so the JS solver keeps running. */
JB.initWasm = async function (bytes) {
  try {
    const imp = { env: { forces: dt => { const s = JB._wcur; if (s && s.extra) s.extra(dt); } } };
    const { instance } = await WebAssembly.instantiate(bytes, imp);
    JB.wasm = instance.exports; JB.wasmReady = typeof JB.wasm.wb_step === 'function'; return JB.wasmReady;
  } catch (e) { JB.wasmError = String((e && e.message) || e); return false; }
};
JB.loadWasm = async function (url) { try { const r = await fetch(url); if (!r.ok) throw new Error('HTTP ' + r.status + ' for ' + url); return await JB.initWasm(await r.arrayBuffer()); } catch (e) { JB.wasmError = String((e && e.message) || e); return false; } };
return JB;
});
