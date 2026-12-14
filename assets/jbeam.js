/* WebNG JBeam: lenient JBeam parser, compiler and node-beam soft-body solver.
   Pure JS (no DOM, no Babylon), so it runs in the physics worker, on the page and under Node for tests.
   Model: nodes (point masses) joined by beams (spring + damper, plastic yield, breaking), skin triangles for collision,
   semi-implicit Euler at a fixed step (960 Hz), impulse-based contacts against a height-field terrain and static boxes/capsules. */
(function (root, factory) { if (typeof module === 'object' && module.exports) module.exports = factory(); else root.JB = factory(); })(typeof self !== 'undefined' ? self : this, function () {
'use strict';
const JB = {};
const clamp = (x, a, b) => x < a ? a : x > b ? b : x;

/* ------------------------------------------------------------ lenient JBeam parser (comments, optional commas) */
JB.parse = function (src) {
  let i = 0; const n = src.length;
  const line = () => { let l = 1; for (let k = 0; k < i && k < n; k++) if (src[k] === '\n') l++; return l; };
  const fail = m => { throw new Error('JBeam parse error line ' + line() + ': ' + m); };
  const ws = () => { for (;;) { const c = src[i];
    if (c === ' ' || c === '\n' || c === '\t' || c === '\r' || c === ',') i++;
    else if (c === '/' && src[i + 1] === '/') { while (i < n && src[i] !== '\n') i++; }
    else if (c === '/' && src[i + 1] === '*') { const e = src.indexOf('*/', i + 2); i = e < 0 ? n : e + 2; }
    else break; } };
  const str = () => { if (src[i] !== '"') fail('expected a string'); let j = i + 1; while (j < n && src[j] !== '"') { if (src[j] === '\\') j++; j++; } const s = JSON.parse(src.slice(i, j + 1)); i = j + 1; return s; };
  const val = () => { ws(); const c = src[i];
    if (c === '{') { i++; const o = {}; for (;;) { ws(); if (i >= n) fail('unterminated object'); if (src[i] === '}') { i++; return o; } const k = str(); ws(); if (src[i] !== ':') fail('expected ":"'); i++; o[k] = val(); } }
    if (c === '[') { i++; const a = []; for (;;) { ws(); if (i >= n) fail('unterminated array'); if (src[i] === ']') { i++; return a; } a.push(val()); } }
    if (c === '"') return str();
    let j = i; while (j < n && !/[\s,\]\}:]/.test(src[j])) j++;
    const t = src.slice(i, j); i = j;
    if (t === 'true') return true; if (t === 'false') return false; if (t === 'null') return null;
    const x = Number(t); if (t === '' || Number.isNaN(x)) fail('bad token "' + t + '"'); return x; };
  const v = val(); ws(); if (i < n) fail('trailing text'); return v;
};

/* parse a .jbeam text and return the vehicle definition (first top-level entry) */
JB.load = function (text) { const o = JB.parse(text); if (o.nodes) return o; const k = Object.keys(o)[0]; return o[k]; };

/* tiny arithmetic evaluator for "$var*0.5+0.1" style values */
function evalExpr(s, vars) {
  const t = String(s).replace(/\$([A-Za-z_]\w*)/g, (m, k) => { if (!(k in vars)) throw new Error('JBeam: unknown variable $' + k); return '(' + Number(vars[k]) + ')'; });
  let p = 0; const sp = () => { while (t[p] === ' ') p++; };
  const prim = () => { sp(); if (t[p] === '(') { p++; const v = add(); sp(); if (t[p] !== ')') throw new Error('JBeam: missing ) in "' + s + '"'); p++; return v; }
    if (t[p] === '-') { p++; return -prim(); } if (t[p] === '+') { p++; return prim(); }
    const m = /^(\d+\.?\d*|\.\d+)(e[+-]?\d+)?/i.exec(t.slice(p)); if (!m) throw new Error('JBeam: bad expression "' + s + '"'); p += m[0].length; return Number(m[0]); };
  const mul = () => { let v = prim(); for (;;) { sp(); if (t[p] === '*') { p++; v *= prim(); } else if (t[p] === '/') { p++; v /= prim(); } else return v; } };
  const add = () => { let v = mul(); for (;;) { sp(); if (t[p] === '+') { p++; v += mul(); } else if (t[p] === '-') { p++; v -= mul(); } else return v; } };
  const v = add(); sp(); if (p < t.length) throw new Error('JBeam: bad expression "' + s + '"'); return v;
}
JB.evalExpr = evalExpr;

/* ------------------------------------------------------------ compiler: JBeam tables -> typed arrays */
const BT = { normal: 0, bounded: 1, support: 2, hydro: 3 };
JB.compile = function (def, userVars, opt) {
  opt = opt || {}; const dt = opt.dt || 1 / 960, cfl = opt.cfl || 1.25;
  const vars = Object.assign({}, def.variables || {}, userVars || {});
  const num = v => typeof v === 'string' ? (v.indexOf('$') >= 0 ? evalExpr(v, vars) : Number(v)) : v;
  const truthy = o => o === undefined || o === null || (typeof o === 'string' ? !!evalExpr(o, vars) : !!o);
  const nodes = [], idx = new Map(), gid = new Map(), groups = [];
  const grp = name => { name = name || 'body'; if (!gid.has(name)) { gid.set(name, groups.length); groups.push({ name, nodes: [], beams: [], tris: [] }); } return gid.get(name); };
  /* nodes */
  { let M = {}, hdr = null;
    for (const row of def.nodes || []) {
      if (!Array.isArray(row)) { Object.assign(M, row); continue; }
      if (!hdr) { hdr = row; continue; }
      const o = Object.assign({}, M); if (row.length > 4 && typeof row[row.length - 1] === 'object') Object.assign(o, row[row.length - 1]);
      if (!truthy(o.if)) continue;
      const name = row[0]; if (idx.has(name)) throw new Error('JBeam: duplicate node ' + name);
      const g = grp(o.group); idx.set(name, nodes.length);
      nodes.push({ name, x: num(row[1]), y: num(row[2]), z: num(row[3]), m: num(o.nodeWeight === undefined ? 5 : o.nodeWeight), g, col: o.collision === false ? 0 : 1, rad: num(o.radius === undefined ? .05 : o.radius), fr: num(o.frictionCoef === undefined ? .6 : o.frictionCoef) });
      groups[g].nodes.push(nodes.length - 1);
    } }
  const nn = nodes.length, N = name => { if (!idx.has(name)) throw new Error('JBeam: unknown node ' + name); return idx.get(name); };
  /* beams */
  const B = []; { let M = {}, hdr = null;
    for (const row of def.beams || []) {
      if (!Array.isArray(row)) { Object.assign(M, row); continue; }
      if (!hdr) { hdr = row; continue; }
      const o = Object.assign({}, M); if (row.length > 2 && typeof row[row.length - 1] === 'object') Object.assign(o, row[row.length - 1]);
      if (!truthy(o.if)) continue;
      const a = N(row[0]), b = N(row[1]); if (a === b) continue;
      const ty = BT[String(o.beamType || 'normal').replace('|', '').toLowerCase()]; if (ty === undefined) throw new Error('JBeam: bad beamType ' + o.beamType);
      B.push({ a, b, ty, k: num(o.beamSpring === undefined ? 1e6 : o.beamSpring), c: num(o.beamDamp === undefined ? 200 : o.beamDamp), def: num(o.beamDeform === undefined ? 1e9 : o.beamDeform), str: num(o.beamStrength === undefined ? 1e9 : o.beamStrength),
        lb: num(o.beamLongBound === undefined ? 1e9 : o.beamLongBound), sb: num(o.beamShortBound === undefined ? 1e9 : o.beamShortBound), lk: num(o.beamLimitSpring === undefined ? 1e6 : o.beamLimitSpring), droop: o.beamDroop === undefined ? NaN : num(o.beamDroop), bump: o.beamBump === undefined ? NaN : num(o.beamBump), pre: num(o.beamPreload === undefined ? 0 : o.beamPreload),
        hyd: o.hydro || null, hr: num(o.hydroRange === undefined ? .1 : o.hydroRange), g: grp(o.group || nodes[a].g >= 0 && groups[nodes[a].g].name), name: o.name || '' });
    } }
  const nb0 = B.length;
  /* stability: an explicit step needs (ksum/m)*dt^2 below a limit at every node.
     v4 'node budget': every node may carry ksum/m <= budget/dt^2; a node over its budget scales ALL its beams by the same factor (their stiffness ratios survive), a beam takes the smaller factor of its two ends.
     The old rule gave each beam only an equal share (m/degree) of the lighter end, which starved dense, light clusters (frame, cab, knuckles) and made the truck jelly. opt.stab = 'old' restores it. */
  const deg = new Int32Array(nn); for (const b of B) { deg[b.a]++; deg[b.b]++; }
  let clamped = 0; const dt2 = dt * dt, zeta = opt.zeta === undefined ? .12 : opt.zeta, budget = opt.budget || 1.6;
  if (opt.stab === 'old') {
    for (const b of B) { const ma = nodes[b.a].m / deg[b.a], mb = nodes[b.b].m / deg[b.b], kmax = cfl * cfl / dt2 * Math.min(ma, mb) * 0.5; if (b.k > kmax) { b.k = kmax; clamped++; } }
  } else {
    const ks = new Float64Array(nn), sc = new Float64Array(nn).fill(1);
    for (const b of B) { ks[b.a] += b.k; ks[b.b] += b.k; }
    for (let i = 0; i < nn; i++) { const r = ks[i] * dt2 / nodes[i].m; if (r > budget) sc[i] = budget / r; }
    for (const b of B) { const s = Math.min(sc[b.a], sc[b.b]); if (s < 1) { b.k *= s; clamped++; } }
  }
  const ksum = new Float64Array(nn); for (const b of B) { ksum[b.a] += b.k; ksum[b.b] += b.k; }
  for (const b of B) { const ma = nodes[b.a].m / deg[b.a], mb = nodes[b.b].m / deg[b.b];
    const me = nodes[b.a].m * nodes[b.b].m / (nodes[b.a].m + nodes[b.b].m), cmax = 0.7 * me / dt; if (b.ty !== BT.bounded && b.ty !== BT.hydro) { const cf = 2 * zeta * Math.sqrt(b.k * me); if (b.c < cf) b.c = cf; } if (b.c > cmax) b.c = cmax; if (b.lk > b.k * 4 && b.ty === BT.bounded) { /* bump stops stay stiff but stable */ b.lk = Math.min(b.lk, cfl * cfl / dt2 * Math.min(ma, mb) * 0.5); } }
  const nb = B.length, C = { nn, nb, dt, vars, names: nodes.map(n => n.name), idx, nclamped: clamped };
  C.rx = new Float64Array(nn * 3); C.mass = new Float64Array(nn); C.invm = new Float64Array(nn); C.ng = new Int32Array(nn); C.col = new Uint8Array(nn); C.rad = new Float64Array(nn); C.fr = new Float64Array(nn);
  nodes.forEach((n, i) => { C.rx[i * 3] = n.x; C.rx[i * 3 + 1] = n.y; C.rx[i * 3 + 2] = n.z; C.mass[i] = n.m; C.invm[i] = 1 / n.m; C.ng[i] = n.g; C.col[i] = n.col; C.rad[i] = n.rad; C.fr[i] = n.fr; });
  C.ba = new Int32Array(nb); C.bb = new Int32Array(nb); C.bt = new Uint8Array(nb); C.bk = new Float64Array(nb); C.bc = new Float64Array(nb); C.bdef = new Float64Array(nb); C.bstr = new Float64Array(nb);
  C.blb = new Float64Array(nb); C.bsb = new Float64Array(nb); C.blk = new Float64Array(nb); C.bhiA = new Float64Array(nb).fill(NaN); C.bloA = new Float64Array(nb).fill(NaN); C.bl0 = new Float64Array(nb); C.bg = new Int32Array(nb); C.bhyd = new Int32Array(nb).fill(-1); C.bhr = new Float64Array(nb); C.bname = new Array(nb);
  const hch = []; let tm = 0;
  B.forEach((b, i) => { C.ba[i] = b.a; C.bb[i] = b.b; C.bt[i] = b.ty; C.bk[i] = b.k; C.bc[i] = b.c; C.bdef[i] = b.def; C.bstr[i] = b.str; C.blb[i] = b.lb; C.bsb[i] = b.sb; C.blk[i] = b.lk; C.bg[i] = b.g; C.bname[i] = b.name;
    const dx = nodes[b.b].x - nodes[b.a].x, dy = nodes[b.b].y - nodes[b.a].y, dz = nodes[b.b].z - nodes[b.a].z, L = Math.sqrt(dx * dx + dy * dy + dz * dz);
    C.bl0[i] = L + (b.pre ? b.pre / b.k : 0); if (b.droop === b.droop) C.bhiA[i] = L + b.droop; if (b.bump === b.bump) C.bloA[i] = L - b.bump;   // absolute travel limits measured from the drawn (design) length   // beamPreload: force (N) the spring carries in the rest pose, so the rest length is longer than the drawn length
    if (b.hyd) { let h = hch.indexOf(b.hyd); if (h < 0) { h = hch.length; hch.push(b.hyd); } C.bhyd[i] = h; C.bhr[i] = b.hr; }
    groups[b.g].beams.push(i); });
  C.hydNames = hch;
  /* skin triangles */
  const T = []; { let M = {}, hdr = null;
    for (const row of def.triangles || []) {
      if (!Array.isArray(row)) { Object.assign(M, row); continue; }
      if (!hdr) { hdr = row; continue; }
      const o = Object.assign({}, M); if (row.length > 3 && typeof row[row.length - 1] === 'object') Object.assign(o, row[row.length - 1]);
      if (!truthy(o.if)) continue; T.push([N(row[0]), N(row[1]), N(row[2]), grp(o.group)]); } }
  C.nt = T.length; C.ta = new Int32Array(C.nt); C.tb = new Int32Array(C.nt); C.tc = new Int32Array(C.nt); C.tg = new Int32Array(C.nt);
  T.forEach((t, i) => { C.ta[i] = t[0]; C.tb[i] = t[1]; C.tc[i] = t[2]; C.tg[i] = t[3]; groups[t[3]].tris.push(i); });
  /* wheels */
  C.wheels = (def.wheels || []).filter(w => truthy(w.if)).map((w, i) => ({ i, name: w.name, n1: N(w.n1), n2: N(w.n2), side: w.side || 1, radius: num(w.radius), width: num(w.width === undefined ? .31 : w.width), steer: w.steer ? 1 : 0, drive: w.drive ? 1 : 0, front: w.front ? 1 : 0, brake: num(w.brake === undefined ? 1 : w.brake), hand: w.hand ? 1 : 0, inertia: num(w.inertia === undefined ? 1.3 : w.inertia), top: w.top ? N(w.top) : -1, bar: w.bar || '' }));
  C.arb = (def.arb || []).map(a => ({ a: C.wheels.findIndex(w => w.name === a.a), b: C.wheels.findIndex(w => w.name === a.b), k: num(a.k) }));
  C.panels = def.panels || {}; C.comps = def.components || {}; C.info = def.information || {}; C.core = (def.core || ['frame', 'cab']).map(g => gid.get(g)).filter(g => g !== undefined);
  C.groups = groups; C.gid = gid;
  /* attach beams per group: beams with exactly one end inside the group; their live ratio tells when a panel has come off */
  const inG = groups.map(g => { const s = new Uint8Array(nn); g.nodes.forEach(i => s[i] = 1); return s; });
  groups.forEach((g, k) => { g.attach = []; for (let b = 0; b < nb; b++) if (inG[k][C.ba[b]] !== inG[k][C.bb[b]]) g.attach.push(b); });
  let m = 0; for (let i = 0; i < nn; i++) m += C.mass[i]; C.totalMass = m;
  return C;
};

/* ------------------------------------------------------------ world: height-field terrain + static boxes and capsules */
class World {
  constructor(o) {
    const N = o.N, VV = N + 1; this.N = N; this.CS = o.CS; this.HALF = o.HALF; this.VV = VV;
    this.h = new Float32Array(VV * VV); const p = o.pos; for (let k = 0; k < VV * VV; k++) this.h[k] = p[k * 3 + 1];
    this.S = []; this.cell = 8; this.G = Math.ceil(2 * o.HALF / this.cell) + 1; this.grid = new Array(this.G * this.G).fill(null);
    for (const s of (o.statics || [])) this.add(s);
    this.stamp = new Int32Array(this.S.length + 1); this.sc = 0; this._n = [0, 1, 0]; this._m = [0, 1, 0];
  }
  add(s) {
    const [qx, qy, qz, qw] = s.q, m = [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw), 2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw), 2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)];   // local->world, row major
    const o = { t: s.s === 'box' ? 0 : 1, c: s.p.slice(), m, fr: s.fr || .9 };
    let ex, ey, ez;
    if (o.t === 0) { o.h = s.a.slice(); ex = Math.abs(m[0]) * s.a[0] + Math.abs(m[1]) * s.a[1] + Math.abs(m[2]) * s.a[2]; ey = Math.abs(m[3]) * s.a[0] + Math.abs(m[4]) * s.a[1] + Math.abs(m[5]) * s.a[2]; ez = Math.abs(m[6]) * s.a[0] + Math.abs(m[7]) * s.a[1] + Math.abs(m[8]) * s.a[2]; }
    else { o.r = s.a[1]; o.hs = s.s === 'caps' ? s.a[0] : Math.max(.01, s.a[0] - s.a[1]); o.ax = [m[1], m[4], m[7]]; ex = Math.abs(o.ax[0]) * o.hs + o.r; ey = Math.abs(o.ax[1]) * o.hs + o.r; ez = Math.abs(o.ax[2]) * o.hs + o.r; }
    o.min = [o.c[0] - ex, o.c[1] - ey, o.c[2] - ez]; o.max = [o.c[0] + ex, o.c[1] + ey, o.c[2] + ez];
    const id = this.S.length; this.S.push(o);
    const G = this.G, c = this.cell, H = this.HALF, x0 = clamp(Math.floor((o.min[0] + H) / c), 0, G - 1), x1 = clamp(Math.floor((o.max[0] + H) / c), 0, G - 1), z0 = clamp(Math.floor((o.min[2] + H) / c), 0, G - 1), z1 = clamp(Math.floor((o.max[2] + H) / c), 0, G - 1);
    for (let i = x0; i <= x1; i++) for (let j = z0; j <= z1; j++) { const k = i * G + j; (this.grid[k] || (this.grid[k] = [])).push(id); }
  }
  hn(x, z, n) {
    const CS = this.CS, VV = this.VV, H = this.h, lim = this.N - 1e-6; let u = clamp((x + this.HALF) / CS, 0, lim), v = clamp((z + this.HALF) / CS, 0, lim);
    const i = u | 0, j = v | 0, fu = u - i, fv = v - j, a = i * VV + j, ha = H[a], hb = H[a + 1], hc = H[a + VV], hd = H[a + VV + 1]; let h, gx, gz;
    if (fu + fv <= 1) { h = ha + fu * (hc - ha) + fv * (hb - ha); gx = (hc - ha) / CS; gz = (hb - ha) / CS; } else { h = hd + (1 - fu) * (hb - hd) + (1 - fv) * (hc - hd); gx = (hd - hb) / CS; gz = (hd - hc) / CS; }
    if (n) { const il = 1 / Math.sqrt(gx * gx + 1 + gz * gz); n[0] = -gx * il; n[1] = il; n[2] = -gz * il; } return h;
  }
  cellOf(x, z) { const G = this.G; const i = clamp(Math.floor((x + this.HALF) / this.cell), 0, G - 1), j = clamp(Math.floor((z + this.HALF) / this.cell), 0, G - 1); return this.grid[i * G + j]; }
  /* penetration depth of a point (terrain and statics); normal in out[0..2]; returns 0 when free */
  probe(px, py, pz, out, fr) {
    const n = this._n; const h = this.hn(px, pz, n); let best = 0, nf = 1;
    let d = (h - py) * n[1]; if (d > 0) { best = d; out[0] = n[0]; out[1] = n[1]; out[2] = n[2]; }
    const cl = this.cellOf(px, pz);
    if (cl) for (let q = 0; q < cl.length; q++) { const s = this.S[cl[q]];
      if (px < s.min[0] || px > s.max[0] || py < s.min[1] || py > s.max[1] || pz < s.min[2] || pz > s.max[2]) continue;
      const m = s.m, dx = px - s.c[0], dy = py - s.c[1], dz = pz - s.c[2];
      if (s.t === 0) {
        const lx = m[0] * dx + m[3] * dy + m[6] * dz, ly = m[1] * dx + m[4] * dy + m[7] * dz, lz = m[2] * dx + m[5] * dy + m[8] * dz, h0 = s.h[0] - Math.abs(lx), h1 = s.h[1] - Math.abs(ly), h2 = s.h[2] - Math.abs(lz);
        if (h0 <= 0 || h1 <= 0 || h2 <= 0) continue;
        let k = 0, dd = h0; if (h1 < dd) { dd = h1; k = 1; } if (h2 < dd) { dd = h2; k = 2; }
        if (dd > best) { best = dd; const sg = (k === 0 ? lx : k === 1 ? ly : lz) < 0 ? -1 : 1; out[0] = m[k] * sg; out[1] = m[3 + k] * sg; out[2] = m[6 + k] * sg; nf = s.fr; }
      } else {
        const ax = s.ax, t = clamp(dx * ax[0] + dy * ax[1] + dz * ax[2], -s.hs, s.hs), qx = px - s.c[0] - ax[0] * t, qy = py - s.c[1] - ax[1] * t, qz = pz - s.c[2] - ax[2] * t, dist = Math.sqrt(qx * qx + qy * qy + qz * qz), dd = s.r - dist;
        if (dd > best && dist > 1e-6) { best = dd; out[0] = qx / dist; out[1] = qy / dist; out[2] = qz / dist; nf = s.fr; }
      }
    }
    if (fr) fr[0] = nf; return best;
  }
}
JB.World = World;

/* triangle vs oriented box (SAT in box space, half extents h). Returns depth (0 = no overlap); local normal points from the box to the triangle */
const _ax = new Float64Array(3), _res = new Float64Array(4);
function triBox(v, h, out) {
  let best = 1e30, bx = 0, by = 0, bz = 0;
  const e0x = v[3] - v[0], e0y = v[4] - v[1], e0z = v[5] - v[2], e1x = v[6] - v[3], e1y = v[7] - v[4], e1z = v[8] - v[5], e2x = v[0] - v[6], e2y = v[1] - v[7], e2z = v[2] - v[8];
  const test = (ax, ay, az, bias) => {
    const l2 = ax * ax + ay * ay + az * az; if (l2 < 1e-12) return true; const il = 1 / Math.sqrt(l2); ax *= il; ay *= il; az *= il;
    const p0 = v[0] * ax + v[1] * ay + v[2] * az, p1 = v[3] * ax + v[4] * ay + v[5] * az, p2 = v[6] * ax + v[7] * ay + v[8] * az;
    const tmin = Math.min(p0, p1, p2), tmax = Math.max(p0, p1, p2), r = h[0] * Math.abs(ax) + h[1] * Math.abs(ay) + h[2] * Math.abs(az);
    if (tmin >= r || tmax <= -r) return false;
    const d1 = r - tmin, d2 = tmax + r;   // push the triangle toward +a (d1) or -a (d2)
    if (d1 < d2) { if (d1 * bias < best) { best = d1 * bias; bx = ax; by = ay; bz = az; } } else if (d2 * bias < best) { best = d2 * bias; bx = -ax; by = -ay; bz = -az; }
    return true; };
  if (!test(1, 0, 0, 1) || !test(0, 1, 0, 1) || !test(0, 0, 1, 1)) return 0;
  if (!test(e0y * e1z - e0z * e1y, e0z * e1x - e0x * e1z, e0x * e1y - e0y * e1x, 1)) return 0;
  const E = [e0x, e0y, e0z, e1x, e1y, e1z, e2x, e2y, e2z];
  for (let k = 0; k < 3; k++) { const ex = E[k * 3], ey = E[k * 3 + 1], ez = E[k * 3 + 2];
    if (!test(0, -ez, ey, 1.08) || !test(ez, 0, -ex, 1.08) || !test(-ey, ex, 0, 1.08)) return 0; }
  out[0] = bx; out[1] = by; out[2] = bz; return best >= 1e29 ? 0 : best;
}
/* closest point on triangle (Ericson). Writes point to q[0..2] and barycentric weights to w[0..2]; returns squared distance */
function closestTri(px, py, pz, v, q, w) {
  const ax = v[0], ay = v[1], az = v[2], bx = v[3], by = v[4], bz = v[5], cx = v[6], cy = v[7], cz = v[8];
  const abx = bx - ax, aby = by - ay, abz = bz - az, acx = cx - ax, acy = cy - ay, acz = cz - az, apx = px - ax, apy = py - ay, apz = pz - az;
  const d1 = abx * apx + aby * apy + abz * apz, d2 = acx * apx + acy * apy + acz * apz;
  let u, vv, ww;
  if (d1 <= 0 && d2 <= 0) { u = 1; vv = 0; ww = 0; }
  else { const bpx = px - bx, bpy = py - by, bpz = pz - bz, d3 = abx * bpx + aby * bpy + abz * bpz, d4 = acx * bpx + acy * bpy + acz * bpz;
    if (d3 >= 0 && d4 <= d3) { u = 0; vv = 1; ww = 0; }
    else { const vc = d1 * d4 - d3 * d2;
      if (vc <= 0 && d1 >= 0 && d3 <= 0) { const t = d1 / (d1 - d3); u = 1 - t; vv = t; ww = 0; }
      else { const cpx = px - cx, cpy = py - cy, cpz = pz - cz, d5 = abx * cpx + aby * cpy + abz * cpz, d6 = acx * cpx + acy * cpy + acz * cpz;
        if (d6 >= 0 && d5 <= d6) { u = 0; vv = 0; ww = 1; }
        else { const vb = d5 * d2 - d1 * d6;
          if (vb <= 0 && d2 >= 0 && d6 <= 0) { const t = d2 / (d2 - d6); u = 1 - t; vv = 0; ww = t; }
          else { const va = d3 * d6 - d5 * d4;
            if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) { const t = (d4 - d3) / ((d4 - d3) + (d5 - d6)); u = 0; vv = 1 - t; ww = t; }
            else { const den = 1 / (va + vb + vc); vv = vb * den; ww = vc * den; u = 1 - vv - ww; } } } } } }
  w[0] = u; w[1] = vv; w[2] = ww;
  q[0] = u * ax + vv * bx + ww * cx; q[1] = u * ay + vv * by + ww * cy; q[2] = u * az + vv * bz + ww * cz;
  const dx = px - q[0], dy = py - q[1], dz = pz - q[2]; return dx * dx + dy * dy + dz * dz;
}

/* ------------------------------------------------------------ solver */
class Soft {
  constructor(C, world) {
    this.C = C; this.w = world; const n = C.nn, m = C.nb;
    this.x = new Float64Array(n * 3); this.v = new Float64Array(n * 3); this.f = new Float64Array(n * 3);
    this.l0 = new Float64Array(m); this.alive = new Uint8Array(m); this.hyd = new Float64Array(Math.max(1, C.hydNames.length)); this.hydT = new Float64Array(Math.max(1, C.hydNames.length));
    this.broken = []; this.hits = []; this.simT = 0; this.q = [0, 0, 0, 1]; this.pos = [0, 0, 0]; this.com = [0, 0, 0]; this.c0 = [0, 0, 0];
    this.cdn = 0.5 * 1.2 * (opt0.cda) / n; this.groundMu = .55; this.tmp = new Float64Array(16); this.nrm = [0, 1, 0]; this.tv = new Float64Array(12); this.qb = new Float64Array(3); this.wb = new Float64Array(3);
    this.coreIdx = []; for (const g of C.core) for (const i of C.groups[g].nodes) this.coreIdx.push(i); this.coreIdx = Int32Array.from(this.coreIdx);
    let M = 0, cx = 0, cy = 0, cz = 0; for (const i of this.coreIdx) { M += C.mass[i]; cx += C.mass[i] * C.rx[i * 3]; cy += C.mass[i] * C.rx[i * 3 + 1]; cz += C.mass[i] * C.rx[i * 3 + 2]; } this.cM = M; this.c0 = [cx / M, cy / M, cz / M];
    /* body damping: pulls every node's velocity toward the rigid motion of the core (centre-of-mass velocity + spin), so structural wobble dies out without slowing the truck itself.
       Wheel groups and the axle are left out (they move on the suspension). gdamp = 1/s, 0 turns it off. */
    this.gdamp = 16; this.gmask = new Uint8Array(n); for (let i = 0; i < n; i++) { const nm = C.groups[C.ng[i]].name; this.gmask[i] = /^w[FR][LR]$|^diff$/.test(nm) ? 0 : 1; }
    this.extra = null; this.drag = null; this.reset(0, 0, 0, 0);
  }
  /* model origin goes to (px,py,pz), rotated by yaw; all damage is wiped */
  reset(px, py, pz, yaw) {
    const C = this.C, c = Math.cos(yaw), s = Math.sin(yaw), x = this.x;
    for (let i = 0; i < C.nn; i++) { const rx = C.rx[i * 3], ry = C.rx[i * 3 + 1], rz = C.rx[i * 3 + 2]; x[i * 3] = px + c * rx + s * rz; x[i * 3 + 1] = py + ry; x[i * 3 + 2] = pz - s * rx + c * rz; }
    this.v.fill(0); this.l0.set(C.bl0); this.alive.fill(1); this.hyd.fill(0); this.hydT.fill(0); this.broken.length = 0; this.hits.length = 0;
    this.q = [0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2)]; this.fit();
  }
  /* rigid transform of the model origin (shape matching on the core nodes) */
  fit() {
    const C = this.C, x = this.x, ci = this.coreIdx, rx = C.rx, mass = C.mass; let cx = 0, cy = 0, cz = 0;
    for (let k = 0; k < ci.length; k++) { const i = ci[k], m = mass[i]; cx += m * x[i * 3]; cy += m * x[i * 3 + 1]; cz += m * x[i * 3 + 2]; }
    cx /= this.cM; cy /= this.cM; cz /= this.cM; const c0 = this.c0; this.com[0] = cx; this.com[1] = cy; this.com[2] = cz;
    const A = this.tmp; A.fill(0);   // A[col*3+row]: column j = sum m * (x-c) * (r-c0)_j
    for (let k = 0; k < ci.length; k++) { const i = ci[k], m = mass[i], px = x[i * 3] - cx, py = x[i * 3 + 1] - cy, pz = x[i * 3 + 2] - cz, qx = rx[i * 3] - c0[0], qy = rx[i * 3 + 1] - c0[1], qz = rx[i * 3 + 2] - c0[2];
      A[0] += m * px * qx; A[1] += m * py * qx; A[2] += m * pz * qx; A[3] += m * px * qy; A[4] += m * py * qy; A[5] += m * pz * qy; A[6] += m * px * qz; A[7] += m * py * qz; A[8] += m * pz * qz; }
    let [qx, qy, qz, qw] = this.q;
    for (let it = 0; it < 6; it++) {
      const R = quatMat(qx, qy, qz, qw); let ox = 0, oy = 0, oz = 0, dsum = 0;
      for (let j = 0; j < 3; j++) { const rx_ = R[j], ry_ = R[3 + j], rz_ = R[6 + j], ax = A[j * 3], ay = A[j * 3 + 1], az = A[j * 3 + 2];   // R column j is (R[j],R[3+j],R[6+j])
        ox += ry_ * az - rz_ * ay; oy += rz_ * ax - rx_ * az; oz += rx_ * ay - ry_ * ax; dsum += rx_ * ax + ry_ * ay + rz_ * az; }
      const den = Math.abs(dsum) + 1e-9, wx = ox / den, wy = oy / den, wz = oz / den, ang = Math.sqrt(wx * wx + wy * wy + wz * wz); if (ang < 1e-10) break;
      const sa = Math.sin(ang / 2) / ang, dx = wx * sa, dy = wy * sa, dz = wz * sa, dw = Math.cos(ang / 2);
      const nx = dw * qx + dx * qw + dy * qz - dz * qy, ny = dw * qy + dy * qw + dz * qx - dx * qz, nz = dw * qz + dz * qw + dx * qy - dy * qx, nw = dw * qw - dx * qx - dy * qy - dz * qz, il = 1 / Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw);
      qx = nx * il; qy = ny * il; qz = nz * il; qw = nw * il; }
    this.q[0] = qx; this.q[1] = qy; this.q[2] = qz; this.q[3] = qw;
    const R = quatMat(qx, qy, qz, qw); this.R = R;
    this.pos[0] = cx - (R[0] * c0[0] + R[1] * c0[1] + R[2] * c0[2]); this.pos[1] = cy - (R[3] * c0[0] + R[4] * c0[1] + R[5] * c0[2]); this.pos[2] = cz - (R[6] * c0[0] + R[7] * c0[1] + R[8] * c0[2]);
  }
  /* node displacement in model space (what the render skin needs) */
  localDisp(out, rest) {
    const C = this.C, x = this.x, R = this.R, c = this.com, c0 = this.c0, rx = rest || C.rx;
    for (let i = 0; i < C.nn; i++) { const px = x[i * 3] - c[0], py = x[i * 3 + 1] - c[1], pz = x[i * 3 + 2] - c[2];
      out[i * 3] = R[0] * px + R[3] * py + R[6] * pz + c0[0] - rx[i * 3]; out[i * 3 + 1] = R[1] * px + R[4] * py + R[7] * pz + c0[1] - rx[i * 3 + 1]; out[i * 3 + 2] = R[2] * px + R[5] * py + R[8] * pz + c0[2] - rx[i * 3 + 2]; }
  }
  /* 0..1 damage per group: plastic shortening and broken beams */
  groupDamage(out, live) {
    const C = this.C, l0 = this.l0, bl0 = C.bl0, al = this.alive;
    for (let g = 0; g < C.groups.length; g++) { const bs = C.groups[g].beams; let s = 0, br = 0, n = 0;
      for (let k = 0; k < bs.length; k++) { const b = bs[k]; if (C.bt[b] === 3) continue; n++; if (!al[b]) br++; else s += Math.min(1, Math.abs(l0[b] - bl0[b]) / (bl0[b] * .2)); }
      out[g] = n ? Math.min(1, (s / n) * 1.4 + (br / n) * 1.6) : 0;
      if (live) { const at = C.groups[g].attach; let a = 0; for (let k = 0; k < at.length; k++) if (al[at[k]]) a++; live[g] = at.length ? a / at.length : 1; } }
  }
  /* force a group's attach beams to snap (panels falling off on purpose) */
  release(g) { const at = this.C.groups[g].attach; for (const b of at) if (this.alive[b]) { this.alive[b] = 0; this.broken.push(b); } }
  /* rigid-body motion of the core nodes: centre-of-mass velocity and angular velocity (omega = I^-1 L) */
  rigidVel(out) {
    const x = this.x, v = this.v, ci = this.coreIdx, mass = this.C.mass; let M = 0, cx = 0, cy = 0, cz = 0, vx = 0, vy = 0, vz = 0;
    for (let k = 0; k < ci.length; k++) { const i = ci[k], m = mass[i], j = i * 3; M += m; cx += m * x[j]; cy += m * x[j + 1]; cz += m * x[j + 2]; vx += m * v[j]; vy += m * v[j + 1]; vz += m * v[j + 2]; }
    cx /= M; cy /= M; cz /= M; vx /= M; vy /= M; vz /= M;
    let Lx = 0, Ly = 0, Lz = 0, xx = 0, yy = 0, zz = 0, xy = 0, xz = 0, yz = 0;
    for (let k = 0; k < ci.length; k++) { const i = ci[k], m = mass[i], j = i * 3, rx = x[j] - cx, ry = x[j + 1] - cy, rz = x[j + 2] - cz, ux = v[j] - vx, uy = v[j + 1] - vy, uz = v[j + 2] - vz;
      Lx += m * (ry * uz - rz * uy); Ly += m * (rz * ux - rx * uz); Lz += m * (rx * uy - ry * ux);
      xx += m * rx * rx; yy += m * ry * ry; zz += m * rz * rz; xy += m * rx * ry; xz += m * rx * rz; yz += m * ry * rz; }
    const Ixx = yy + zz, Iyy = xx + zz, Izz = xx + yy, a = Ixx, b = -xy, c = -xz, d = Iyy, e = -yz, f = Izz;   // symmetric inertia [[a,b,c],[b,d,e],[c,e,f]]
    const A = d * f - e * e, Bc = c * e - b * f, Cc = b * e - c * d, det = a * A + b * Bc + c * Cc;
    let wx = 0, wy = 0, wz = 0;
    if (Math.abs(det) > 1e-9) { const D = a * f - c * c, E = b * c - a * e, F = a * d - b * b;
      wx = (A * Lx + Bc * Ly + Cc * Lz) / det; wy = (Bc * Lx + D * Ly + E * Lz) / det; wz = (Cc * Lx + E * Ly + F * Lz) / det; }
    out[0] = cx; out[1] = cy; out[2] = cz; out[3] = vx; out[4] = vy; out[5] = vz; out[6] = wx; out[7] = wy; out[8] = wz;
  }
  step(dt) {
    const C = this.C, nn = C.nn, nb = C.nb, x = this.x, v = this.v, f = this.f, ba = C.ba, bb = C.bb, bt = C.bt, bk = C.bk, bc = C.bc, bdef = C.bdef, bstr = C.bstr, l0 = this.l0, al = this.alive, mass = C.mass, bl0 = C.bl0;
    for (let i = 0; i < nn; i++) { const k = i * 3; f[k] = 0; f[k + 1] = -9.81 * mass[i]; f[k + 2] = 0; }
    for (let b = 0; b < nb; b++) {
      if (!al[b]) continue;
      const a3 = ba[b] * 3, b3 = bb[b] * 3, dx = x[b3] - x[a3], dy = x[b3 + 1] - x[a3 + 1], dz = x[b3 + 2] - x[a3 + 2], L2 = dx * dx + dy * dy + dz * dz; if (L2 < 1e-12) continue;
      const L = Math.sqrt(L2), il = 1 / L, nx = dx * il, ny = dy * il, nz = dz * il, ty = bt[b], k = bk[b];
      let rest = l0[b]; if (ty === 3) rest += this.hyd[C.bhyd[b]] * C.bhr[b];
      const ext = L - rest, relv = (v[b3] - v[a3]) * nx + (v[b3 + 1] - v[a3 + 1]) * ny + (v[b3 + 2] - v[a3 + 2]) * nz;
      let F = k * ext, Fd = bc[b] * relv;
      if (ty === 2) { if (ext < 0) { F = 0; Fd = 0; } }
      else {
        const dl = bdef[b]; if (F > dl) { l0[b] += (F - dl) / k * .85; if (l0[b] > bl0[b] * 1.7) l0[b] = bl0[b] * 1.7; F = k * (L - l0[b]); } else if (F < -dl * .8) { l0[b] -= (-F - dl * .8) / k * .85; if (l0[b] < bl0[b] * .22) l0[b] = bl0[b] * .22; F = k * (L - l0[b]); }
        if (ty === 1) { const ha = C.bhiA[b], la = C.bloA[b], hi = ha === ha ? ha : rest * (1 + C.blb[b]), lo = la === la ? la : rest * (1 - C.bsb[b]); if (L > hi) F += C.blk[b] * (L - hi); else if (L < lo) F += C.blk[b] * (L - lo); }
      }
      if (F > bstr[b] || -F > bstr[b]) { al[b] = 0; this.broken.push(b); continue; }
      F += Fd; const fx = F * nx, fy = F * ny, fz = F * nz;
      f[a3] += fx; f[a3 + 1] += fy; f[a3 + 2] += fz; f[b3] -= fx; f[b3 + 1] -= fy; f[b3 + 2] -= fz;
    }
    if (this.extra) this.extra(dt);
    if (this.gdamp > 0) { const r = this._rv || (this._rv = new Float64Array(9)); this.rigidVel(r); const g = this.gdamp, gm = this.gmask, cx = r[0], cy = r[1], cz = r[2], vx = r[3], vy = r[4], vz = r[5], wx = r[6], wy = r[7], wz = r[8];
      for (let i = 0; i < nn; i++) { if (!gm[i]) continue; const k = i * 3, rx = x[k] - cx, ry = x[k + 1] - cy, rz = x[k + 2] - cz, m = g * mass[i];
        f[k] -= m * (v[k] - vx - (wy * rz - wz * ry)); f[k + 1] -= m * (v[k + 1] - vy - (wz * rx - wx * rz)); f[k + 2] -= m * (v[k + 2] - vz - (wx * ry - wy * rx)); } }
    const dg = this.drag;   // Ctrl+drag in the page: a spring pulls one node toward a point (force-limited so it nudges, not teleports)
    if (dg) { const k = dg.i * 3; let fx = dg.k * (dg.x - x[k]) - 300 * v[k], fy = dg.k * (dg.y - x[k + 1]) - 300 * v[k + 1], fz = dg.k * (dg.z - x[k + 2]) - 300 * v[k + 2]; const m = Math.sqrt(fx * fx + fy * fy + fz * fz), lim = dg.max; if (m > lim) { const q = lim / m; fx *= q; fy *= q; fz *= q; } f[k] += fx; f[k + 1] += fy; f[k + 2] += fz; }
    const cd = this.cdn, invm = C.invm;
    for (let i = 0; i < nn; i++) { const k = i * 3, vx = v[k], vy = v[k + 1], vz = v[k + 2], sp = Math.sqrt(vx * vx + vy * vy + vz * vz), im = invm[i], dr = cd * sp * im;
      v[k] = vx + (f[k] * im - dr * vx) * dt; v[k + 1] = vy + (f[k + 1] * im - dr * vy) * dt; v[k + 2] = vz + (f[k + 2] * im - dr * vz) * dt;
      x[k] += v[k] * dt; x[k + 1] += v[k + 1] * dt; x[k + 2] += v[k + 2] * dt; }
    this.collide(dt); this.simT += dt;
  }
  /* generic contact on up to three nodes (weights w): normal n (from the obstacle outward), penetration depth d */
  contact(i0, i1, i2, w0, w1, w2, nx, ny, nz, d, mu, px, py, pz) {
    const C = this.C, v = this.v, x = this.x, im = C.invm;
    const a = i0 * 3, b = i1 >= 0 ? i1 * 3 : 0, c = i2 >= 0 ? i2 * 3 : 0, W1 = i1 >= 0 ? w1 : 0, W2 = i2 >= 0 ? w2 : 0;
    const inv = w0 * w0 * im[i0] + (i1 >= 0 ? W1 * W1 * im[i1] : 0) + (i2 >= 0 ? W2 * W2 * im[i2] : 0); if (inv <= 0) return;
    const cvx = w0 * v[a] + W1 * v[b] + W2 * v[c], cvy = w0 * v[a + 1] + W1 * v[b + 1] + W2 * v[c + 1], cvz = w0 * v[a + 2] + W1 * v[b + 2] + W2 * v[c + 2];
    const vn = cvx * nx + cvy * ny + cvz * nz, corr = Math.min(d, .2) * .8 / inv;
    x[a] += nx * corr * w0 * im[i0]; x[a + 1] += ny * corr * w0 * im[i0]; x[a + 2] += nz * corr * w0 * im[i0];
    if (i1 >= 0) { x[b] += nx * corr * W1 * im[i1]; x[b + 1] += ny * corr * W1 * im[i1]; x[b + 2] += nz * corr * W1 * im[i1]; }
    if (i2 >= 0) { x[c] += nx * corr * W2 * im[i2]; x[c + 1] += ny * corr * W2 * im[i2]; x[c + 2] += nz * corr * W2 * im[i2]; }
    if (vn >= 0) return;
    const J = -vn / inv; let tx = cvx - vn * nx, ty = cvy - vn * ny, tz = cvz - vn * nz; const vt = Math.sqrt(tx * tx + ty * ty + tz * tz);
    let jt = 0; if (vt > 1e-6) { jt = Math.min(mu * J, vt / inv); tx /= vt; ty /= vt; tz /= vt; }
    const k0 = J * w0 * im[i0], t0 = jt * w0 * im[i0];
    v[a] += nx * k0 - tx * t0; v[a + 1] += ny * k0 - ty * t0; v[a + 2] += nz * k0 - tz * t0;
    if (i1 >= 0) { const k1 = J * W1 * im[i1], t1 = jt * W1 * im[i1]; v[b] += nx * k1 - tx * t1; v[b + 1] += ny * k1 - ty * t1; v[b + 2] += nz * k1 - tz * t1; }
    if (i2 >= 0) { const k2 = J * W2 * im[i2], t2 = jt * W2 * im[i2]; v[c] += nx * k2 - tx * t2; v[c + 1] += ny * k2 - ty * t2; v[c + 2] += nz * k2 - tz * t2; }
    if ((-vn > 1.1 || (vt > 1.5 && d > .004)) && this.hits.length < 60) this.hits.push({ x: px, y: py, z: pz, nx, ny, nz, vc: -vn, vt, pen: d, J, me: 1 / inv, add: -vn > 1.1 });
  }
  collide(dt) {
    const C = this.C, w = this.w, x = this.x, nn = C.nn, n = this.nrm, col = C.col, rad = C.rad;
    for (let i = 0; i < nn; i++) { if (!col[i]) continue; const k = i * 3, h = w.hn(x[k], x[k + 2], n), d = (h + rad[i] - x[k + 1]) * n[1];
      if (d > 0) this.contact(i, -1, -1, 1, 0, 0, n[0], n[1], n[2], d, this.groundMu, x[k], x[k + 1], x[k + 2]); }
    if (!w.S.length) return;
    const nt = C.nt, ta = C.ta, tb = C.tb, tc = C.tc, S = w.S, G = w.G, H = w.HALF, CELL = w.cell, skin = .04, tv = this.tv, nl = this.nrm, qa = this.qb, bw = this.wb;
    for (let t = 0; t < nt; t++) {
      const a = ta[t] * 3, b = tb[t] * 3, c = tc[t] * 3;
      const minx = Math.min(x[a], x[b], x[c]) - skin, maxx = Math.max(x[a], x[b], x[c]) + skin, minz = Math.min(x[a + 2], x[b + 2], x[c + 2]) - skin, maxz = Math.max(x[a + 2], x[b + 2], x[c + 2]) + skin;
      const miny = Math.min(x[a + 1], x[b + 1], x[c + 1]) - skin, maxy = Math.max(x[a + 1], x[b + 1], x[c + 1]) + skin;
      const i0 = clamp(Math.floor((minx + H) / CELL), 0, G - 1), i1 = clamp(Math.floor((maxx + H) / CELL), 0, G - 1), j0 = clamp(Math.floor((minz + H) / CELL), 0, G - 1), j1 = clamp(Math.floor((maxz + H) / CELL), 0, G - 1);
      const stampBase = ++w.sc;
      for (let i = i0; i <= i1; i++) for (let j = j0; j <= j1; j++) { const cl = w.grid[i * G + j]; if (!cl) continue;
        for (let q = 0; q < cl.length; q++) { const si = cl[q]; if (w.stamp[si] === stampBase) continue; w.stamp[si] = stampBase; const s = S[si];
          if (maxx < s.min[0] || minx > s.max[0] || maxy < s.min[1] || miny > s.max[1] || maxz < s.min[2] || minz > s.max[2]) continue;
          const m = s.m, ccx = s.c[0], ccy = s.c[1], ccz = s.c[2];
          if (s.t === 0) {
            for (let k = 0; k < 3; k++) { const p = (k === 0 ? a : k === 1 ? b : c), dx = x[p] - ccx, dy = x[p + 1] - ccy, dz = x[p + 2] - ccz; tv[k * 3] = m[0] * dx + m[3] * dy + m[6] * dz; tv[k * 3 + 1] = m[1] * dx + m[4] * dy + m[7] * dz; tv[k * 3 + 2] = m[2] * dx + m[5] * dy + m[8] * dz; }
            const hh = this._h || (this._h = [0, 0, 0]); hh[0] = s.h[0] + skin; hh[1] = s.h[1] + skin; hh[2] = s.h[2] + skin;
            const d = triBox(tv, hh, nl); if (d <= 0) continue;
            closestTri(0, 0, 0, tv, qa, bw);
            const wx = m[0] * nl[0] + m[1] * nl[1] + m[2] * nl[2], wy = m[3] * nl[0] + m[4] * nl[1] + m[5] * nl[2], wz = m[6] * nl[0] + m[7] * nl[1] + m[8] * nl[2];
            this.contact(ta[t], tb[t], tc[t], bw[0], bw[1], bw[2], wx, wy, wz, d, s.fr * .6, x[a] * bw[0] + x[b] * bw[1] + x[c] * bw[2], x[a + 1] * bw[0] + x[b + 1] * bw[1] + x[c + 1] * bw[2], x[a + 2] * bw[0] + x[b + 2] * bw[1] + x[c + 2] * bw[2]);
          } else {
            const ax = s.ax, K = Math.min(40, Math.ceil(s.hs / .2) + 1); let bd = 1e30, bk = -1;
            for (let k = 0; k < K; k++) { const tt = K > 1 ? -s.hs + 2 * s.hs * k / (K - 1) : 0; tv[0] = ccx + ax[0] * tt; tv[1] = ccy + ax[1] * tt; tv[2] = ccz + ax[2] * tt;
              const tri = this._tr || (this._tr = new Float64Array(9)); tri[0] = x[a]; tri[1] = x[a + 1]; tri[2] = x[a + 2]; tri[3] = x[b]; tri[4] = x[b + 1]; tri[5] = x[b + 2]; tri[6] = x[c]; tri[7] = x[c + 1]; tri[8] = x[c + 2];
              const d2 = closestTri(tv[0], tv[1], tv[2], tri, qa, bw); if (d2 < bd) { bd = d2; bk = k; tv[3] = qa[0]; tv[4] = qa[1]; tv[5] = qa[2]; tv[6] = bw[0]; tv[7] = bw[1]; tv[8] = bw[2]; tv[9] = tv[0]; tv[10] = tv[1]; tv[11] = tv[2]; } }
            const dist = Math.sqrt(bd), dep = s.r + skin - dist; if (dep <= 0) continue;
            let nx, ny, nz; if (dist > 1e-5) { nx = (tv[3] - tv[9]) / dist; ny = (tv[4] - tv[10]) / dist; nz = (tv[5] - tv[11]) / dist; } else { nx = 0; ny = 1; nz = 0; }
            this.contact(ta[t], tb[t], tc[t], tv[6], tv[7], tv[8], nx, ny, nz, dep, s.fr * .6, tv[3], tv[4], tv[5]);
          }
        } }
    }
  }
}
function quatMat(x, y, z, w) { return [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]; }
const opt0 = { cda: 1.0 };
JB.Soft = Soft; JB.quatMat = quatMat; JB.triBox = triBox; JB.closestTri = closestTri;
return JB;
});
