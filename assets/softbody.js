/* WebNG.drive soft body: a custom JBeam-style node/beam solver.
   Loaded by the page (rest layout, skinning, node view) and by assets/physics-worker.js (the solver itself, 960 Hz).
   Model in one line: ~150 mass nodes joined by ~1000 spring-damper beams that yield plastically (permanent dents) and break (tearing, panels falling off).
   The nodes live in a floating body frame that follows the Jolt rigid body (wheels, suspension and drivetrain stay in Jolt). The solver receives the frame motion every
   Jolt step, derives the inertial (pseudo) forces and the wheel support forces from it, runs K sub-steps, resolves node vs world collisions (terrain, trees, rocks, rails, buildings)
   with hard impulses and hands the summed impulse back to the frame. Pure functions and typed arrays only, so it also runs headless in Node (see the self test at the bottom of the repo notes). */
(function (root) {
'use strict';
const JB = {};
const SQ = Math.sqrt, ABS = Math.abs, MIN = Math.min, MAX = Math.max;

/* ------------------------------------------------------------------ truck definition (the "jbeam") */
JB.truckDef = function () {
  const nodes = [], ix = {};
  const A = (n, x, y, z, g, rn) => { ix[n] = nodes.length; nodes.push({ n, x, y, z, g, rn: rn || .07 }); };
  const S = (n, x, y, z, g, rn) => { A(n + 'L', x, y, z, g, rn); A(n + 'R', -x, y, z, g, rn); };   // L = +x, R = -x
  const FZ = [2.25, 1.608, .9, .2, -.5, -1.0, -1.608, -2.2, -2.8];
  FZ.forEach((z, i) => S('fr' + i, .55, -.35, z, 'frame', .09));
  S('hubF', .77, -.42, 1.608, 'hub', .05); S('hubR', .77, -.42, -1.608, 'hub', .05);
  [[-.3, 2.0], [-.3, .2], [-.3, -.4], [-.3, -2.5]].forEach(([y, z], i) => A('xm' + i, 0, y, z, 'xmem', .08));
  S('tw', .6, .45, 1.6, 'tower', .07); S('twR', .6, .45, -1.6, 'tower', .07);
  // engine block (8 nodes), radiator, gearbox, axle, tank, exhaust
  [[-.1, 1.25], [-.1, 1.85]].forEach(([y, z], i) => S('enB' + i, .3, y, z, 'eng', .1));
  [[.3, 1.35], [.3, 1.75]].forEach(([y, z], i) => S('enT' + i, .28, y, z, 'eng', .1));
  S('rdB', .45, -.05, 2.02, 'rad', .07); S('rdT', .45, .5, 2.02, 'rad', .07);
  [.95, .45, -.1].forEach((z, i) => A('tr' + i, 0, -.25, z, 'trans', .08));
  S('dfE', .4, -.42, -1.608, 'diff', .08); A('dfM', 0, -.42, -1.608, 'diff', .08);
  S('tk', .3, -.35, -1.85, 'tank', .08); S('tkB', .3, -.35, -2.4, 'tank', .08);
  [1.0, 0, -1.0, -2.3].forEach((z, i) => A('ex' + i, -.4, -.42, z, 'exh', .05));
  // cab
  [.6, .1, -.4].forEach((z, i) => S('cfl' + i, .8, -.05, z, 'cab', .08));
  [.62, .1, -.4].forEach((z, i) => S('cbl' + i, .82, .52, z, 'cab', .08));
  S('crf', .74, 1.03, .32, 'cab', .09); S('crr', .74, 1.03, -.3, 'cab', .09); A('crm', 0, 1.03, 0, 'cab', .09);
  S('fwB', .5, .0, .62, 'cab', .08); S('fwT', .5, .5, .62, 'cab', .08);
  S('seat', .35, .1, -.1, 'seat', .08); S('dash', .4, .42, .5, 'dash', .06); A('steer', .36, .52, .3, 'dash', .06);
  // panels (parts)
  S('dr', .9, .45, .45, 'door', .07); S('drB', .9, .45, -.3, 'door', .07); S('drC', .9, 0, .45, 'door', .07); S('drD', .9, 0, -.3, 'door', .07);
  S('fdA', .82, .6, 1.95, 'fender', .07); S('fdB', .85, .62, 1.3, 'fender', .07); S('fdC', .85, .6, .75, 'fender', .07); S('fdD', .86, .1, 1.9, 'fender', .07); S('fdE', .86, .1, .75, 'fender', .07);
  [.75, 1.4, 2.05].forEach((z, i) => [-.55, 0, .55].forEach((x, j) => A('hd' + i + j, x, .62 - i * .03, z, 'hood', .07)));
  S('gl', .45, .15, 2.18, 'grille', .07); S('glT', .45, .5, 2.18, 'grille', .07);
  [-.9, -.45, 0, .45, .9].forEach((x, i) => A('fb' + i, x, -.05, x === 0 ? 2.4 : ABS(x) > .8 ? 2.2 : 2.35, 'fbump', .1));
  S('rb', .85, -.1, -2.92, 'rbump', .1); S('rbM', .3, -.1, -2.95, 'rbump', .1);
  [-.6, -1.55, -2.5].forEach((z, i) => { S('bf' + i, .7, -.02, z, 'bed', .08); if (i) A('bfm' + i, 0, -.02, z, 'bed', .08); });
  A('bfm0', 0, -.02, -.6, 'bed', .08);
  [-.6, -1.55, -2.5].forEach((z, i) => { S('bsT' + i, .92, .55, z, 'bedside', .07); S('bsB' + i, .92, 0, z, 'bedside', .07); });
  S('tg', .78, .5, -2.85, 'tailgate', .07); S('tgB', .78, 0, -2.85, 'tailgate', .07);

  // per-group masses [kg total]; the compiler rescales to the exact vehicle mass
  const MASS = { frame: 230, hub: 168, xmem: 25, tower: 24, eng: 215, rad: 22, trans: 70, diff: 85, tank: 55, exh: 30, cab: 170, seat: 50, dash: 25, door: 56, fender: 28, hood: 22, grille: 8, fbump: 20, rbump: 18, bed: 55, bedside: 36, tailgate: 20 };
  const PART = { door: 'door', fender: 'fender', hood: 'hood', grille: 'grille', fbump: 'fbump', rbump: 'rbump', bedside: 'bed', tailgate: 'tailgate' };

  // beam classes: k [N/m], zeta (damping ratio), def [N] (plastic onset), str [N] (breaks), cm (compression yield factor), pl (plastic rate), sk (outer skin: collision mid points)
  const CLS = {
    frame:  { k: 9e5, z: .05, def: 36000, str: 95000, cm: .85, pl: .9 },
    cab:    { k: 6e5, z: .05, def: 24000, str: 62000, cm: .8, pl: .9 },
    inter:  { k: 3e5, z: .06, def: 12000, str: 30000, cm: .8, pl: .9 },
    eng:    { k: 1.2e6, z: .04, def: 150000, str: 400000, cm: 1, pl: .8 },
    mount:  { k: 2.4e5, z: .08, def: 15000, str: 36000, cm: .8, pl: .9 },
    arm:    { k: 8e5, z: .05, def: 48000, str: 110000, cm: .85, pl: .9 },
    skin:   { k: 1.6e5, z: .07, def: 4200, str: 11500, cm: .7, pl: 1, sk: 1 },
    attach: { k: 1.9e5, z: .07, def: 7000, str: 15500, cm: .8, pl: .9, sk: 1 },
    bump:   { k: 2.6e5, z: .07, def: 9000, str: 24000, cm: .7, pl: 1, sk: 1 },
    exh:    { k: 5e4, z: .08, def: 2600, str: 6500, cm: .6, pl: 1 },
    tank:   { k: 1.2e5, z: .07, def: 7000, str: 18000, cm: .7, pl: 1 }
  };
  const beams = [], seen = new Set();
  const gi = g => { const o = []; nodes.forEach((n, i) => { if (g.includes(n.g)) o.push(i); }); return o; };
  const link = (ga, gb, dmax, cls, o) => {
    const a = gi(ga), b = ga === gb || (ga.length === gb.length && ga.every((q, i) => q === gb[i])) ? a : gi(gb), dmin = (o && o.dmin) || 0;
    for (const i of a) for (const j of b) {
      if (i === j) continue; const key = i < j ? i * 1000 + j : j * 1000 + i; if (seen.has(key)) continue;
      const p = nodes[i], q = nodes[j], d = SQ((p.x - q.x) ** 2 + (p.y - q.y) ** 2 + (p.z - q.z) ** 2);
      if (d > dmax || d < dmin || d < .05) continue;
      if (o && o.sameSide && ((p.x > .01) !== (q.x > .01)) && ABS(p.x) > .01 && ABS(q.x) > .01) continue;
      seen.add(key); beams.push({ a: i, b: j, c: cls, part: o && o.part !== undefined ? o.part : -1, ar: o && o.ar || 0, ks: o && o.ks || 1 });
    }
  };
  const parts = [];
  const mkPart = (name, grp, side, frac) => { parts.push({ name, grp, side, frac: frac || .6 }); return parts.length - 1; };
  // chassis
  link(['frame'], ['frame'], 1.45, 'frame');
  link(['frame'], ['xmem'], 1.6, 'frame'); link(['xmem'], ['xmem'], 1.9, 'frame');
  link(['tower'], ['frame'], 2.2, 'frame', { dmin: .5 }); link(['tower'], ['tower'], 1.4, 'frame');
  // suspension arms (hub to chassis); the wheel load enters the body here
  const hubs = [];
  ['hubFL', 'hubFR', 'hubRL', 'hubRR'].forEach((nm, w) => {
    const h = ix[nm], s0 = beams.length;
    nodes.forEach((n, i) => { if (n.g === 'frame' || n.g === 'tower') { const d = SQ((n.x - nodes[h].x) ** 2 + (n.y - nodes[h].y) ** 2 + (n.z - nodes[h].z) ** 2); if (d < 1.35) { const key = h * 1000 + i; if (!seen.has(key)) { seen.add(key); beams.push({ a: h, b: i, c: 'arm', part: -1, ar: 1, ks: 1 }); } } } });
    hubs.push({ node: h, arms: [s0, beams.length], w });
  });
  // rear axle: hubs to the axle housing
  link(['diff'], ['diff'], 1.2, 'eng'); link(['hub'], ['diff'], .95, 'arm', { dmin: .1 });
  // powertrain
  link(['eng'], ['eng'], 1.1, 'eng');
  link(['eng'], ['frame', 'xmem', 'tower'], 1.0, 'mount'); link(['rad'], ['rad'], .9, 'inter'); link(['rad'], ['frame', 'tower', 'eng'], .95, 'mount');
  link(['trans'], ['trans'], 1.1, 'eng'); link(['trans'], ['eng'], 1.0, 'eng'); link(['trans'], ['frame', 'xmem'], .95, 'mount');
  link(['diff'], ['frame', 'xmem'], 1.15, 'mount');
  link(['tank'], ['tank'], .9, 'tank'); link(['tank'], ['frame', 'xmem'], .9, 'mount');
  link(['exh'], ['exh'], 1.4, 'exh', { dmin: .5 }); link(['exh'], ['frame', 'xmem'], .75, 'exh');
  // cab
  link(['cab'], ['cab'], 1.15, 'cab'); link(['cab'], ['frame', 'xmem', 'tower'], .75, 'mount', { ks: 1 });
  link(['seat', 'dash'], ['seat', 'dash', 'cab'], .85, 'inter'); link(['seat'], ['frame', 'xmem'], .8, 'mount');
  // panels as parts
  const pDoorL = mkPart('doorL', 'door', 1, .55), pDoorR = mkPart('doorR', 'door', -1, .55);
  const pFdL = mkPart('fenderL', 'fender', 1, .6), pFdR = mkPart('fenderR', 'fender', -1, .6);
  const pHood = mkPart('hood', 'hood', 0, .55), pGr = mkPart('grille', 'grille', 0, .5), pFb = mkPart('fbump', 'fbump', 0, .55), pRb = mkPart('rbump', 'rbump', 0, .55);
  const pBdL = mkPart('bedL', 'bedside', 1, .6), pBdR = mkPart('bedR', 'bedside', -1, .6), pTg = mkPart('tailgate', 'tailgate', 0, .5);
  const side = (n, s) => s === 0 || (s > 0 ? n.x > 0 : n.x < 0);
  const mine = (pi, grp) => { const s = parts[pi].side; return nodes.map((n, i) => n.g === grp && side(n, s) ? i : -1).filter(i => i >= 0); };
  const lk2 = (A_, B_, dmax, cls, part, ar) => {
    for (const i of A_) for (const j of B_) {
      if (i === j) continue; const key = i < j ? i * 1000 + j : j * 1000 + i; if (seen.has(key)) continue;
      const p = nodes[i], q = nodes[j], d = SQ((p.x - q.x) ** 2 + (p.y - q.y) ** 2 + (p.z - q.z) ** 2); if (d > dmax || d < .05) continue;
      seen.add(key); beams.push({ a: i, b: j, c: cls, part, ar: ar || 0, ks: 1 });
    }
  };
  const ids = g => nodes.map((n, i) => n.g === g ? i : -1).filter(i => i >= 0);
  const bodyN = ids('cab').concat(ids('frame'), ids('rad'), ids('xmem'), ids('tower'), ids('bed'));
  [[pDoorL, 'door', 'cab', .8], [pDoorR, 'door', 'cab', .8], [pFdL, 'fender', 'fender', .7], [pFdR, 'fender', 'fender', .7], [pHood, 'hood', 'hood', .7], [pGr, 'grille', 'grille', .7], [pFb, 'fbump', 'fbump', .7], [pRb, 'rbump', 'rbump', .7], [pBdL, 'bedside', 'bedside', .7], [pBdR, 'bedside', 'bedside', .7], [pTg, 'tailgate', 'tailgate', .7]].forEach(([pi, grp]) => {
    const pn = mine(pi, grp);
    lk2(pn, pn, 1.25, grp === 'fbump' || grp === 'rbump' ? 'bump' : 'skin', -1);      // the panel's own skin (never counts as an attachment)
  });
  // attachments (hinges, latches, bolts): they decide when a panel lets go
  const near = (pi, grp, targets, d, ar) => lk2(mine(pi, grp), targets, d, 'attach', pi, ar);
  const sideT = (s, arr) => arr.filter(i => side(nodes[i], s));
  near(pDoorL, 'door', sideT(1, ids('cab')), .75); near(pDoorR, 'door', sideT(-1, ids('cab')), .75);
  near(pFdL, 'fender', sideT(1, ids('cab').concat(ids('frame'), ids('tower'), ids('rad'))), .95); near(pFdR, 'fender', sideT(-1, ids('cab').concat(ids('frame'), ids('tower'), ids('rad'))), .95);
  near(pHood, 'hood', ids('fender').concat(ids('cab'), ids('rad'), ids('grille'), ids('tower')), .8);
  near(pGr, 'grille', ids('rad').concat(ids('frame'), ids('fender')), .8); near(pFb, 'fbump', ids('frame').concat(ids('grille'), ids('xmem'), ids('rad')), .95);
  near(pRb, 'rbump', ids('frame').concat(ids('bed'), ids('tailgate'), ids('xmem')), .95);
  near(pBdL, 'bedside', sideT(1, ids('bed').concat(ids('frame'), ids('tailgate'), ids('cab'))), .95); near(pBdR, 'bedside', sideT(-1, ids('bed').concat(ids('frame'), ids('tailgate'), ids('cab'))), .95);
  near(pTg, 'tailgate', ids('bedside').concat(ids('bed'), ids('rbump'), ids('frame')), .95);
  // bed floor
  link(['bed'], ['bed'], 1.25, 'cab'); link(['bed'], ['frame', 'xmem'], .8, 'mount');
  // panels lean on neighbouring structure (support beams: only push)
  return { nodes, beams, parts, hubs, MASS, PART, CLS, ix };
};

/* ------------------------------------------------------------------ compiler: arrays for the solver (deterministic, so page and worker agree) */
JB.compile = function (def, o) {
  o = o || {}; const dt = o.dt || 1 / 960, M = o.mass || 1600, n = def.nodes.length, nb = def.beams.length;
  const m = { n, nb, dt, rest: new Float32Array(n * 3), mass: new Float64Array(n), rn: new Float32Array(n), grp: [], names: [], ix: def.ix, parts: [], hubs: def.hubs, CLS: def.CLS };
  const cnt = {}; def.nodes.forEach(p => cnt[p.g] = (cnt[p.g] || 0) + 1);
  let tot = 0; def.nodes.forEach((p, i) => { m.rest[i * 3] = p.x; m.rest[i * 3 + 1] = p.y; m.rest[i * 3 + 2] = p.z; m.mass[i] = (def.MASS[p.g] || 10) / cnt[p.g]; m.rn[i] = p.rn; m.grp.push(p.g); m.names.push(p.n); tot += m.mass[i]; });
  for (let i = 0; i < n; i++) m.mass[i] *= M / tot;
  m.A = new Uint16Array(nb); m.B = new Uint16Array(nb); m.Lr = new Float64Array(nb); m.K = new Float64Array(nb); m.C = new Float64Array(nb); m.DEF = new Float64Array(nb); m.DEFC = new Float64Array(nb); m.STR = new Float64Array(nb);
  m.PL = new Float64Array(nb); m.KIND = new Uint8Array(nb); m.PART = new Int16Array(nb); m.SKIN = new Uint8Array(nb); m.CLASS = [];
  const ksum = new Float64Array(n);
  def.beams.forEach((b, i) => {
    const c = def.CLS[b.c], p = def.nodes[b.a], q = def.nodes[b.b], L = SQ((p.x - q.x) ** 2 + (p.y - q.y) ** 2 + (p.z - q.z) ** 2);
    m.A[i] = b.a; m.B[i] = b.b; m.Lr[i] = L; m.K[i] = c.k * (b.ks || 1); m.DEF[i] = c.def; m.DEFC[i] = c.def * c.cm; m.STR[i] = c.str; m.PL[i] = c.pl; m.PART[i] = b.part; m.SKIN[i] = c.sk ? 1 : 0; m.CLASS.push(b.c);
    ksum[b.a] += m.K[i]; ksum[b.b] += m.K[i];
  });
  // stability conditioning: explicit integration needs (w*dt)^2 < ~2.4 on every node, so beams on light nodes get softer
  const lim = 2.3 / (dt * dt);
  for (let it = 0; it < 4; it++) {
    ksum.fill(0); for (let i = 0; i < nb; i++) { ksum[m.A[i]] += m.K[i]; ksum[m.B[i]] += m.K[i]; }
    for (let i = 0; i < nb; i++) { const a = m.A[i], b = m.B[i], fa = m.mass[a] * lim / ksum[a], fb = m.mass[b] * lim / ksum[b], f = MIN(1, fa, fb); if (f < 1) { m.K[i] *= f; } }
  }
  for (let i = 0; i < nb; i++) { const a = m.A[i], b = m.B[i], mr = m.mass[a] * m.mass[b] / (m.mass[a] + m.mass[b]), z = def.CLS[def.beams[i].c].z; m.C[i] = MIN(2 * z * SQ(m.K[i] * mr), .6 * mr / dt); }
  m.kind = new Uint8Array(nb);   // 0 normal, 1 support (push only)
  m.parts = def.parts.map((p, i) => { const nodes = []; def.nodes.forEach((q, j) => { if (q.g === p.grp && (p.side === 0 || (p.side > 0 ? q.x > 0 : q.x < 0))) nodes.push(j); });
    const att = []; for (let b = 0; b < nb; b++) if (m.PART[b] === i) att.push(b); let cx = 0; nodes.forEach(j => cx += def.nodes[j].x); return { name: p.name, nodes, att, frac: p.frac, cx: cx / nodes.length }; });
  m.hubs = def.hubs.map(h => ({ node: h.node, arms: [].concat(...[0].map(() => { const a = []; for (let b = h.arms[0]; b < h.arms[1]; b++) a.push(b); return a; })) }));
  m.mass0 = Float64Array.from(m.mass);
  // beam adjacency for part detaching and for the node viewer
  return m;
};

/* ------------------------------------------------------------------ world: terrain grid and static colliders (built from the same lists the page gives Jolt) */
JB.World = function (N, pos, statics) {
  const w = this; w.N = N; w.CS = 1200 / N; w.HALF = 600; w.VV = N + 1; w.y = new Float32Array(w.VV * w.VV);
  for (let i = 0; i < w.VV * w.VV; i++) w.y[i] = pos[i * 3 + 1];
  w.S = []; w.cell = 16; w.cn = Math.ceil(1200 / w.cell); w.grid = new Map();
  const quatInv = q => [-q[0], -q[1], -q[2], q[3]];
  for (const s of statics) {
    const r = s.s === 'box' ? SQ(s.a[0] ** 2 + s.a[1] ** 2 + s.a[2] ** 2) : s.s === 'caps' ? s.a[0] + s.a[1] : SQ(s.a[0] ** 2 + s.a[1] ** 2);
    const o = { t: s.s === 'box' ? 0 : s.s === 'caps' ? 1 : 2, a: s.a, p: s.p, qi: quatInv(s.q), q: s.q, r, fr: s.fr || .9, id: w.S.length }; w.S.push(o);
    const x0 = Math.floor((s.p[0] - r + w.HALF) / w.cell), x1 = Math.floor((s.p[0] + r + w.HALF) / w.cell), z0 = Math.floor((s.p[2] - r + w.HALF) / w.cell), z1 = Math.floor((s.p[2] + r + w.HALF) / w.cell);
    for (let x = x0; x <= x1; x++) for (let z = z0; z <= z1; z++) { const k = x * w.cn + z; let a = w.grid.get(k); if (!a) w.grid.set(k, a = []); a.push(o); }
  }
  w.stamp = new Int32Array(w.S.length + 1); w.tick = 0; w.cand = [];
};
JB.World.prototype.query = function (x, z, r) {   // statics near a point (candidate list for the current tick)
  const w = this, c = w.cand; c.length = 0; w.tick++;
  const x0 = Math.floor((x - r + w.HALF) / w.cell), x1 = Math.floor((x + r + w.HALF) / w.cell), z0 = Math.floor((z - r + w.HALF) / w.cell), z1 = Math.floor((z + r + w.HALF) / w.cell);
  for (let i = x0; i <= x1; i++) for (let j = z0; j <= z1; j++) { const a = w.grid.get(i * w.cn + j); if (!a) continue; for (const o of a) if (w.stamp[o.id] !== w.tick) { w.stamp[o.id] = w.tick; c.push(o); } }
  return c;
};
// terrain height and normal at (x,z): same triangulation as the Jolt mesh (a,b,c / c,b,d)
JB.World.prototype.ground = function (x, z, out) {
  const w = this, fx0 = (x + w.HALF) / w.CS, fz0 = (z + w.HALF) / w.CS; let i = Math.floor(fx0), j = Math.floor(fz0);
  if (i < 0 || j < 0 || i >= w.N || j >= w.N) { out[0] = 0; out[1] = 1; out[2] = 0; return -1e9; }
  const fx = fx0 - i, fz = fz0 - j, V = w.VV, y = w.y, ya = y[i * V + j], yb = y[i * V + j + 1], yc = y[(i + 1) * V + j], yd = y[(i + 1) * V + j + 1]; let h, dx, dz;
  if (fx + fz <= 1) { h = ya + fx * (yc - ya) + fz * (yb - ya); dx = (yc - ya) / w.CS; dz = (yb - ya) / w.CS; }
  else { h = yd + (1 - fx) * (yb - yd) + (1 - fz) * (yc - yd); dx = -(yb - yd) / w.CS; dz = -(yc - yd) / w.CS; }
  const il = 1 / SQ(dx * dx + 1 + dz * dz); out[0] = -dx * il; out[1] = il; out[2] = -dz * il; return h;
};
const rotQ = (q, x, y, z, o) => { const ux = q[1] * z - q[2] * y, uy = q[2] * x - q[0] * z, uz = q[0] * y - q[1] * x; o[0] = x + 2 * (q[3] * ux + q[1] * uz - q[2] * uy); o[1] = y + 2 * (q[3] * uy + q[2] * ux - q[0] * uz); o[2] = z + 2 * (q[3] * uz + q[0] * uy - q[1] * ux); };
// sphere (radius r) against a static collider: returns penetration depth (>0) and the outward normal in out[0..2]
const _l = [0, 0, 0], _n = [0, 0, 0];
JB.World.prototype.hit = function (o, x, y, z, r, out) {
  rotQ(o.qi, x - o.p[0], y - o.p[1], z - o.p[2], _l); const lx = _l[0], ly = _l[1], lz = _l[2], a = o.a; let nx, ny, nz, d;
  if (o.t === 0) {
    const cx = lx < -a[0] ? -a[0] : lx > a[0] ? a[0] : lx, cy = ly < -a[1] ? -a[1] : ly > a[1] ? a[1] : ly, cz = lz < -a[2] ? -a[2] : lz > a[2] ? a[2] : lz;
    const dx = lx - cx, dy = ly - cy, dz = lz - cz, dd = dx * dx + dy * dy + dz * dz;
    if (dd > 1e-12) { if (dd >= r * r) return 0; const l = SQ(dd); nx = dx / l; ny = dy / l; nz = dz / l; d = r - l; }
    else { const px = a[0] - ABS(lx), py = a[1] - ABS(ly), pz = a[2] - ABS(lz); nx = ny = nz = 0; if (px <= py && px <= pz) { nx = lx < 0 ? -1 : 1; d = px + r; } else if (py <= pz) { ny = ly < 0 ? -1 : 1; d = py + r; } else { nz = lz < 0 ? -1 : 1; d = pz + r; } }
  } else if (o.t === 1) {
    const cy = ly < -a[0] ? -a[0] : ly > a[0] ? a[0] : ly, dx = lx, dy = ly - cy, dz = lz, dd = dx * dx + dy * dy + dz * dz, R = a[1] + r;
    if (dd >= R * R) return 0; const l = SQ(dd); if (l < 1e-9) { nx = 1; ny = 0; nz = 0; } else { nx = dx / l; ny = dy / l; nz = dz / l; } d = R - l;
  } else {
    const rad = SQ(lx * lx + lz * lz), hh = a[0], R = a[1]; if (ABS(ly) > hh + r || rad > R + r) return 0;
    const cr = MIN(rad, R), cy = ly < -hh ? -hh : ly > hh ? hh : ly, dr = rad - cr, dy = ly - cy, dd = dr * dr + dy * dy;
    if (dd > 1e-12) { if (dd >= r * r) return 0; const l = SQ(dd); const rx = rad > 1e-9 ? lx / rad : 1, rz = rad > 1e-9 ? lz / rad : 0; nx = dr / l * rx; ny = dy / l; nz = dr / l * rz; d = r - l; }
    else { const pr = R - rad, py = hh - ABS(ly); if (pr <= py) { const rx = rad > 1e-9 ? lx / rad : 1, rz = rad > 1e-9 ? lz / rad : 0; nx = rx; ny = 0; nz = rz; d = pr + r; } else { nx = 0; ny = ly < 0 ? -1 : 1; nz = 0; d = py + r; } }
  }
  rotQ(o.q, nx, ny, nz, _n); out[0] = _n[0]; out[1] = _n[1]; out[2] = _n[2]; return d;
};

/* ------------------------------------------------------------------ solver */
function Solver(model) {
  const m = this.m = model, n = m.n, nb = m.nb;
  this.P = new Float64Array(n * 3); this.W = new Float64Array(n * 3); this.F = new Float64Array(n * 3); this.Ar = new Float64Array(n * 3); this.X = new Float64Array(n * 3);
  this.alive = new Uint8Array(n); this.mass = Float64Array.from(m.mass); this.L0 = new Float64Array(nb); this.broken = new Uint8Array(nb); this.S = new Float32Array(nb);
  this.K = Float64Array.from(m.K); this.stress = new Uint8Array(nb); this.partOn = new Uint8Array(m.parts.length); this.partBr = new Int16Array(m.parts.length);
  this.com = [0, -.3, .1]; this.world = null; this.ev = []; this.imp = []; this.drag = { i: -1, t: [0, 0, 0], k: 2.2e4, f: 25000 }; this.sk = 1; this.dirty = 0; this.nan = 0; this.time = 0;
  this.skinMid = []; for (let b = 0; b < nb; b++) if (m.SKIN[b]) this.skinMid.push(b);
  this.vis = 0; this.lastBroken = 0; this.maxW = 0; this.eMax = 0;
  this.reset();
}
Solver.prototype.reset = function () {
  const m = this.m, n = m.n, nb = m.nb;
  for (let i = 0; i < n * 3; i++) { this.P[i] = m.rest[i]; this.W[i] = 0; }
  this.mass.set(m.mass); this.alive.fill(1); this.partOn.fill(1); this.partBr.fill(0); this.broken.fill(0); this.K.set(m.K); this.stress.fill(0);
  for (let b = 0; b < nb; b++) this.L0[b] = m.Lr[b];
  this.setStrength(this.sk); this.ev.length = 0; this.imp.length = 0; this.dirty = 1; this.drag.i = -1; this.nan = 0;
};
Solver.prototype.setStrength = function (sk, grpMul) {   // vehicle setup: structure strength multiplier (roll cage etc.); resets nothing else
  this.sk = sk || 1; const m = this.m; this.DEF = new Float64Array(m.nb); this.DEFC = new Float64Array(m.nb); this.STR = new Float64Array(m.nb);
  for (let b = 0; b < m.nb; b++) { const c = m.CLASS[b], f = (c === 'cab' || c === 'inter') ? this.sk : 1; this.DEF[b] = m.DEF[b] * f; this.DEFC[b] = m.DEFC[b] * f; this.STR[b] = m.STR[b] * f; }
};
Solver.prototype.setWorld = function (w) { this.world = w; };
Solver.prototype.setCOM = function (c) { this.com = [c[0], c[1], c[2]]; };
Solver.prototype.setDrag = function (i, t, f) { this.drag.i = i; if (t) { this.drag.t[0] = t[0]; this.drag.t[1] = t[1]; this.drag.t[2] = t[2]; } if (f) this.drag.f = f; };
Solver.prototype.u = function (out) { const m = this.m, P = this.P, r = m.rest; for (let i = 0; i < m.n * 3; i++) out[i] = P[i] - r[i]; };
// detach a part: its nodes freeze (dead), their beams stop; an event goes out with the part's velocity so the page can throw the mesh
Solver.prototype.dropPart = function (pi, quiet, vel) {
  if (!this.partOn[pi]) return; this.partOn[pi] = 0; const m = this.m, p = m.parts[pi], A = m.A, B = m.B;
  for (const j of p.nodes) { this.alive[j] = 0; }
  for (let b = 0; b < m.nb; b++) if (!this.broken[b] && (!this.alive[A[b]] || !this.alive[B[b]])) this.broken[b] = 1;
  if (!quiet) this.ev.push({ t: 'part', p: pi, v: vel || null });
};
Solver.prototype.breakBeam = function (b) {
  if (this.broken[b]) return; this.broken[b] = 1; const m = this.m, pi = m.PART[b]; this.lastBroken++;
  if (pi >= 0 && this.partOn[pi]) { this.partBr[pi]++; if (this.partBr[pi] >= MAX(2, Math.ceil(m.parts[pi].att.length * m.parts[pi].frac))) { const j = m.parts[pi].nodes[0] * 3, f = this.curFrame; this.dropPart(pi, false, f ? [f.v[0], f.v[1], f.v[2]] : null); } }
  // a wheel hub whose arms are gone lets go
  for (let h = 0; h < m.hubs.length; h++) { const hb = m.hubs[h]; if (this.alive[hb.node] && hb.arms.indexOf(b) >= 0) { let live = 0; for (const a of hb.arms) if (!this.broken[a]) live++; if (live <= 1) { this.alive[hb.node] = 0; for (let q = 0; q < m.nb; q++) if (!this.broken[q] && (m.A[q] === hb.node || m.B[q] === hb.node)) this.broken[q] = 1; this.ev.push({ t: 'hub', w: h }); } } }
};
Solver.prototype.alivePartsMask = function () { return this.partOn; };

// advance one Jolt step: f0/f1 are frame states at the start/end { c: COM world, q: [x,y,z,w], v, w }; dtJ the Jolt step; K sub-steps. Returns the frame correction { dV, dW } to apply to the rigid body.
const _o = [0, 0, 0], _gn = [0, 0, 0], _g2 = [0, 0, 0];
Solver.prototype.advance = function (f0, f1, dtJ, K) {
  const m = this.m, n = m.n, nb = m.nb, dt = dtJ / K, P = this.P, W = this.W, F = this.F, Ar = this.Ar, X = this.X, alive = this.alive, mass = this.mass, com = this.com;
  const A = m.A, B = m.B, L0 = this.L0, KK = this.K, C = m.C, DEF = this.DEF, DEFC = this.DEFC, STR = this.STR, PL = m.PL, broken = this.broken, Lr = m.Lr, stress = this.stress;
  const ax = (f1.v[0] - f0.v[0]) / dtJ, ay = (f1.v[1] - f0.v[1]) / dtJ, az = (f1.v[2] - f0.v[2]) / dtJ, alx = (f1.w[0] - f0.w[0]) / dtJ, aly = (f1.w[1] - f0.w[1]) / dtJ, alz = (f1.w[2] - f0.w[2]) / dtJ;
  const world = this.world, cand = world ? world.query(f1.c[0], f1.c[2], 4.6) : [], hit = [0, 0, 0], gn = [0, 0, 0]; this.curFrame = f1;
  let Jx = 0, Jy = 0, Jz = 0, Lx = 0, Ly = 0, Lz = 0, maxW = 0, emax = 0, anyBreak = 0; this.imp.length = 0; const impBuf = this.impTmp || (this.impTmp = []); impBuf.length = 0;
  const drag = this.drag, hubs = m.hubs;
  let q0 = f0.q, q1 = f1.q; const dotq = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3], sg = dotq < 0 ? -1 : 1;
  for (let s = 1; s <= K; s++) {
    const t = s / K, ti = 1 - t;
    let qx = q0[0] * ti + sg * q1[0] * t, qy = q0[1] * ti + sg * q1[1] * t, qz = q0[2] * ti + sg * q1[2] * t, qw = q0[3] * ti + sg * q1[3] * t; const ql = 1 / SQ(qx * qx + qy * qy + qz * qz + qw * qw); qx *= ql; qy *= ql; qz *= ql; qw *= ql;
    // body -> world rotation R (row major)
    const r00 = 1 - 2 * (qy * qy + qz * qz), r01 = 2 * (qx * qy - qz * qw), r02 = 2 * (qx * qz + qy * qw), r10 = 2 * (qx * qy + qz * qw), r11 = 1 - 2 * (qx * qx + qz * qz), r12 = 2 * (qy * qz - qx * qw), r20 = 2 * (qx * qz - qy * qw), r21 = 2 * (qy * qz + qx * qw), r22 = 1 - 2 * (qx * qx + qy * qy);
    const cx = f0.c[0] * ti + f1.c[0] * t, cy = f0.c[1] * ti + f1.c[1] * t, cz = f0.c[2] * ti + f1.c[2] * t, vx = f0.v[0] * ti + f1.v[0] * t, vy = f0.v[1] * ti + f1.v[1] * t, vz = f0.v[2] * ti + f1.v[2] * t, wx = f0.w[0] * ti + f1.w[0] * t, wy = f0.w[1] * ti + f1.w[1] * t, wz = f0.w[2] * ti + f1.w[2] * t;
    const T = (x, y, z, o) => { o[0] = r00 * x + r10 * y + r20 * z; o[1] = r01 * x + r11 * y + r21 * z; o[2] = r02 * x + r12 * y + r22 * z; };   // world -> body (R^T v)
    T(wx, wy, wz, _o); const wbx = _o[0], wby = _o[1], wbz = _o[2]; T(ax, ay, az, _o); const abx = _o[0], aby = _o[1], abz = _o[2]; T(alx, aly, alz, _o); const lbx = _o[0], lby = _o[1], lbz = _o[2]; T(0, -9.81, 0, _gn); const gbx = _gn[0], gby = _gn[1], gbz = _gn[2];
    // 1) rigid-frame acceleration of every node, and the support the wheels must give for the cloud to follow it
    let Fx = 0, Fy = 0, Fz = 0, Tx = 0, Ty = 0, Tz = 0;
    for (let i = 0; i < n; i++) {
      if (!alive[i]) continue; const k = i * 3, rx = P[k] - com[0], ry = P[k + 1] - com[1], rz = P[k + 2] - com[2];
      const cx1 = wby * rz - wbz * ry, cy1 = wbz * rx - wbx * rz, cz1 = wbx * ry - wby * rx;   // w x r
      const px = abx + (lby * rz - lbz * ry) + (wby * cz1 - wbz * cy1), py = aby + (lbz * rx - lbx * rz) + (wbz * cx1 - wbx * cz1), pz = abz + (lbx * ry - lby * rx) + (wbx * cy1 - wby * cx1);
      Ar[k] = px; Ar[k + 1] = py; Ar[k + 2] = pz;
      const mm = mass[i], dx = (px - gbx) * mm, dy = (py - gby) * mm, dz = (pz - gbz) * mm; Fx += dx; Fy += dy; Fz += dz; Tx += ry * dz - rz * dy; Ty += rz * dx - rx * dz; Tz += rx * dy - ry * dx;
    }
    F.fill(0);
    // 2) distribute the support over the live wheel hubs so that both force and torque match (min-norm solution)
    {
      const hi = []; for (const h of hubs) if (alive[h.node]) hi.push(h.node);
      if (hi.length) {
        const nh = hi.length; let mx = 0, my = 0, mz = 0; for (const i of hi) { mx += P[i * 3] - com[0]; my += P[i * 3 + 1] - com[1]; mz += P[i * 3 + 2] - com[2]; } mx /= nh; my /= nh; mz /= nh;
        const gx = Fx / nh, gy = Fy / nh, gz = Fz / nh; let sxx = 0, syy = 0, szz = 0, sxy = 0, sxz = 0, syz = 0, tx = Tx, ty = Ty, tz = Tz;
        for (const i of hi) { const rx = P[i * 3] - com[0], ry = P[i * 3 + 1] - com[1], rz = P[i * 3 + 2] - com[2], dx = rx - mx, dy = ry - my, dz = rz - mz, d2 = dx * dx + dy * dy + dz * dz;
          sxx += d2 - dx * dx; syy += d2 - dy * dy; szz += d2 - dz * dz; sxy -= dx * dy; sxz -= dx * dz; syz -= dy * dz; tx -= ry * gz - rz * gy; ty -= rz * gx - rx * gz; tz -= rx * gy - ry * gx; }
        // solve S mu = t
        const det = sxx * (syy * szz - syz * syz) - sxy * (sxy * szz - syz * sxz) + sxz * (sxy * syz - syy * sxz); let mux = 0, muy = 0, muz = 0;
        if (ABS(det) > 1e-9) { const id = 1 / det;
          mux = ((syy * szz - syz * syz) * tx + (sxz * syz - sxy * szz) * ty + (sxy * syz - sxz * syy) * tz) * id;
          muy = ((sxz * syz - sxy * szz) * tx + (sxx * szz - sxz * sxz) * ty + (sxy * sxz - sxx * syz) * tz) * id;
          muz = ((sxy * syz - sxz * syy) * tx + (sxy * sxz - sxx * syz) * ty + (sxx * syy - sxy * sxy) * tz) * id; }
        // lambda = -mu x mean ; f_i = g + lambda + mu x r_i = g + mu x (r_i - mean)
        for (const i of hi) { const dx = P[i * 3] - com[0] - mx, dy = P[i * 3 + 1] - com[1] - my, dz = P[i * 3 + 2] - com[2] - mz;
          F[i * 3] += gx + muy * dz - muz * dy; F[i * 3 + 1] += gy + muz * dx - mux * dz; F[i * 3 + 2] += gz + mux * dy - muy * dx; }
      } else { const nA = this.alive.reduce((a, b) => a + b, 0) || 1; for (let i = 0; i < n; i++) if (alive[i]) { F[i * 3] += Fx / nA; F[i * 3 + 1] += Fy / nA; F[i * 3 + 2] += Fz / nA; } }
    }
    // 3) beams
    for (let b = 0; b < nb; b++) {
      if (broken[b]) continue; const ia = A[b] * 3, ib = B[b] * 3, dx = P[ib] - P[ia], dy = P[ib + 1] - P[ia + 1], dz = P[ib + 2] - P[ia + 2], L = SQ(dx * dx + dy * dy + dz * dz) + 1e-12, inv = 1 / L;
      const kb = KK[b]; let fs = kb * (L - L0[b]);
      if (fs > DEF[b]) { L0[b] += (fs - DEF[b]) / kb * PL[b]; fs = kb * (L - L0[b]); }                                   // stretched past yield: permanently longer
      else if (fs < -DEFC[b]) { let nl = L0[b] + (-fs - DEFC[b]) / kb * PL[b] * -1; const lo = Lr[b] * .22; L0[b] = nl < lo ? lo : nl; fs = kb * (L - L0[b]); if (L < lo) fs += 4 * kb * (L - lo); }   // crushed: permanently shorter, with a hard floor
      const af = fs < 0 ? -fs : fs; if (af > STR[b] * (fs < 0 ? 2.6 : 1)) { this.breakBeam(b); anyBreak = 1; continue; }
      stress[b] = af > DEF[b] * 1.5 ? 255 : (af / DEF[b] * 170) | 0;
      const vr = ((W[ib] - W[ia]) * dx + (W[ib + 1] - W[ia + 1]) * dy + (W[ib + 2] - W[ia + 2]) * dz) * inv, f = (fs + C[b] * vr) * inv;
      const fx = f * dx, fy = f * dy, fz = f * dz; F[ia] += fx; F[ia + 1] += fy; F[ia + 2] += fz; F[ib] -= fx; F[ib + 1] -= fy; F[ib + 2] -= fz;
    }
    // 4) node drag (the player pulling a node)
    let dfx = 0, dfy = 0, dfz = 0, di = -1;
    if (drag.i >= 0 && alive[drag.i]) {
      di = drag.i; const k = di * 3; T(0, 0, 0, _o); const rx = P[k] - com[0], ry = P[k + 1] - com[1], rz = P[k + 2] - com[2];
      const X0 = cx + r00 * rx + r01 * ry + r02 * rz, Y0 = cy + r10 * rx + r11 * ry + r12 * rz, Z0 = cz + r20 * rx + r21 * ry + r22 * rz;
      const nvx = vx + wy * (r20 * rx + r21 * ry + r22 * rz) - wz * (r10 * rx + r11 * ry + r12 * rz) + r00 * W[k] + r01 * W[k + 1] + r02 * W[k + 2];
      const nvy = vy + wz * (r00 * rx + r01 * ry + r02 * rz) - wx * (r20 * rx + r21 * ry + r22 * rz) + r10 * W[k] + r11 * W[k + 1] + r12 * W[k + 2];
      const nvz = vz + wx * (r10 * rx + r11 * ry + r12 * rz) - wy * (r00 * rx + r01 * ry + r02 * rz) + r20 * W[k] + r21 * W[k + 1] + r22 * W[k + 2];
      dfx = drag.k * (drag.t[0] - X0) - 1200 * nvx; dfy = drag.k * (drag.t[1] - Y0) - 1200 * nvy; dfz = drag.k * (drag.t[2] - Z0) - 1200 * nvz;
      const fm = SQ(dfx * dfx + dfy * dfy + dfz * dfz); if (fm > drag.f) { const s2 = drag.f / fm; dfx *= s2; dfy *= s2; dfz *= s2; }
      Jx += dfx * dt; Jy += dfy * dt; Jz += dfz * dt; Lx += (Y0 - cy) * dfz * dt - (Z0 - cz) * dfy * dt; Ly += (Z0 - cz) * dfx * dt - (X0 - cx) * dfz * dt; Lz += (X0 - cx) * dfy * dt - (Y0 - cy) * dfx * dt;
    }
    // 5) integrate relative motion (floating frame: gravity, pseudo-forces, Coriolis)
    for (let i = 0; i < n; i++) {
      if (!alive[i]) continue; const k = i * 3, im = 1 / mass[i]; let fx = F[k], fy = F[k + 1], fz = F[k + 2];
      if (i === di) { T(dfx, dfy, dfz, _o); fx += _o[0]; fy += _o[1]; fz += _o[2]; }
      const wxv = W[k], wyv = W[k + 1], wzv = W[k + 2];
      let axr = fx * im + gbx - Ar[k] - 2 * (wby * wzv - wbz * wyv), ayr = fy * im + gby - Ar[k + 1] - 2 * (wbz * wxv - wbx * wzv), azr = fz * im + gbz - Ar[k + 2] - 2 * (wbx * wyv - wby * wxv);
      W[k] = wxv + axr * dt; W[k + 1] = wyv + ayr * dt; W[k + 2] = wzv + azr * dt;
      const sp = W[k] * W[k] + W[k + 1] * W[k + 1] + W[k + 2] * W[k + 2]; if (sp > 6400) { const s2 = 80 / SQ(sp); W[k] *= s2; W[k + 1] *= s2; W[k + 2] *= s2; }
      P[k] += W[k] * dt; P[k + 1] += W[k + 1] * dt; P[k + 2] += W[k + 2] * dt;
      if (sp > maxW) maxW = sp;
    }
    // 6) world positions
    for (let i = 0; i < n; i++) { const k = i * 3, rx = P[k] - com[0], ry = P[k + 1] - com[1], rz = P[k + 2] - com[2]; X[k] = cx + r00 * rx + r01 * ry + r02 * rz; X[k + 1] = cy + r10 * rx + r11 * ry + r12 * rz; X[k + 2] = cz + r20 * rx + r21 * ry + r22 * rz; }
    // 7) collisions: terrain and statics against nodes and beam mid points; hard impulses, the impulse goes to the frame
    if (world) {
      const resolve = (i, j, X0, Y0, Z0, rr, wgt) => {   // i node (and j second node for a mid point, -1 otherwise)
        let dep = 0, nx = 0, ny = 1, nz = 0, fr = .6;
        const gh = world.ground(X0, Z0, gn); if (Y0 - rr < gh) { dep = gh - (Y0 - rr); nx = gn[0]; ny = gn[1]; nz = gn[2]; }
        for (let c = 0; c < cand.length; c++) { const o = cand[c], dd = (X0 - o.p[0]) ** 2 + (Y0 - o.p[1]) ** 2 + (Z0 - o.p[2]) ** 2, rl = o.r + rr; if (dd > rl * rl) continue; const d = world.hit(o, X0, Y0, Z0, rr, hit); if (d > dep) { dep = d; nx = hit[0]; ny = hit[1]; nz = hit[2]; fr = .5; } }
        if (dep <= 0) return;
        const ki = i * 3, kj = j >= 0 ? j * 3 : -1, mi = mass[i], mj = j >= 0 ? mass[j] : 0;
        // velocity of the contact point
        const rxi = X[ki] - cx, ryi = X[ki + 1] - cy, rzi = X[ki + 2] - cz;
        const bx = r00 * W[ki] + r01 * W[ki + 1] + r02 * W[ki + 2], by = r10 * W[ki] + r11 * W[ki + 1] + r12 * W[ki + 2], bz = r20 * W[ki] + r21 * W[ki + 1] + r22 * W[ki + 2];
        let Vx = vx + wy * rzi - wz * ryi + bx, Vy = vy + wz * rxi - wx * rzi + by, Vz = vz + wx * ryi - wy * rxi + bz;
        if (j >= 0) { const rxj = X[kj] - cx, ryj = X[kj + 1] - cy, rzj = X[kj + 2] - cz; const b2x = r00 * W[kj] + r01 * W[kj + 1] + r02 * W[kj + 2], b2y = r10 * W[kj] + r11 * W[kj + 1] + r12 * W[kj + 2], b2z = r20 * W[kj] + r21 * W[kj + 1] + r22 * W[kj + 2];
          Vx = (Vx + vx + wy * rzj - wz * ryj + b2x) * .5; Vy = (Vy + vy + wz * rxj - wx * rzj + b2y) * .5; Vz = (Vz + vz + wx * ryj - wy * rxj + b2z) * .5; }
        const vn = Vx * nx + Vy * ny + Vz * nz; let dvx = 0, dvy = 0, dvz = 0, dvn = 0;
        if (vn < 0) { dvn = -(1.08) * vn; dvx = nx * dvn; dvy = ny * dvn; dvz = nz * dvn;
          const tx = Vx - vn * nx, ty = Vy - vn * ny, tz = Vz - vn * nz, tl = SQ(tx * tx + ty * ty + tz * tz); if (tl > 1e-6) { const dt2 = MIN(tl, fr * dvn); dvx -= tx / tl * dt2; dvy -= ty / tl * dt2; dvz -= tz / tl * dt2; } }
        // position: push the node(s) out relative to the frame
        const push = MIN(dep, .25) * .85; T(nx * push, ny * push, nz * push, _o); const pbx = _o[0], pby = _o[1], pbz = _o[2];
        T(dvx, dvy, dvz, _o); const vbx = _o[0], vby = _o[1], vbz = _o[2];
        const sW = j >= 0 ? .5 : 1;
        P[ki] += pbx; P[ki + 1] += pby; P[ki + 2] += pbz; W[ki] += vbx; W[ki + 1] += vby; W[ki + 2] += vbz;
        let imx = mi * dvx, imy = mi * dvy, imz = mi * dvz, mtot = mi;
        if (j >= 0) { P[kj] += pbx; P[kj + 1] += pby; P[kj + 2] += pbz; W[kj] += vbx; W[kj + 1] += vby; W[kj + 2] += vbz; imx += mj * dvx; imy += mj * dvy; imz += mj * dvz; mtot += mj; }
        Jx += imx; Jy += imy; Jz += imz;
        const px = X0 - cx, py = Y0 - cy, pz = Z0 - cz; Lx += py * imz - pz * imy; Ly += pz * imx - px * imz; Lz += px * imy - py * imx;
        const jm = SQ(imx * imx + imy * imy + imz * imz); if (jm > 400) {   // contact event for sound / fine dents (body-frame point and normal)
          T(X0 - cx + 0, Y0 - cy, Z0 - cz, _o); const lpx = _o[0] + com[0], lpy = _o[1] + com[1], lpz = _o[2] + com[2]; T(nx, ny, nz, _g2);
          impBuf.push(lpx, lpy, lpz, _g2[0], _g2[1], _g2[2], jm, dvn > 0 ? SQ(MAX(0, Vx * Vx + Vy * Vy + Vz * Vz - vn * vn)) : 0, mtot); if (impBuf.length > 90) impBuf.length = 90; }
      };
      for (let i = 0; i < n; i++) { if (!alive[i]) continue; const k = i * 3; const y = X[k + 1]; if (y > 60 + (world.hmax || 0) && cand.length === 0) continue; resolve(i, -1, X[k], X[k + 1], X[k + 2], m.rn[i], 1); }
      const sm = this.skinMid; for (let q = 0; q < sm.length; q++) { const b = sm[q]; if (broken[b]) continue; const a = A[b], bb = B[b]; if (!alive[a] || !alive[bb]) continue; const ka = a * 3, kb2 = bb * 3; resolve(a, bb, (X[ka] + X[kb2]) * .5, (X[ka + 1] + X[kb2 + 1]) * .5, (X[ka + 2] + X[kb2 + 2]) * .5, .05, .5); }
    }
  }
  // 8) hand the summed impulse to the frame; the cloud keeps its absolute velocities, so subtract the same frame change from the relative ones
  let Mt = 0; for (let i = 0; i < n; i++) if (alive[i]) Mt += mass[i];
  const dV = [Jx / Mt, Jy / Mt, Jz / Mt]; let dW = [0, 0, 0];
  if (ABS(Lx) + ABS(Ly) + ABS(Lz) > 1e-9) {
    const qx = f1.q[0], qy = f1.q[1], qz = f1.q[2], qw = f1.q[3], r00 = 1 - 2 * (qy * qy + qz * qz), r01 = 2 * (qx * qy - qz * qw), r02 = 2 * (qx * qz + qy * qw), r10 = 2 * (qx * qy + qz * qw), r11 = 1 - 2 * (qx * qx + qz * qz), r12 = 2 * (qy * qz - qx * qw), r20 = 2 * (qx * qz - qy * qw), r21 = 2 * (qy * qz + qx * qw), r22 = 1 - 2 * (qx * qx + qy * qy);
    let ixx = 0, iyy = 0, izz = 0, ixy = 0, ixz = 0, iyz = 0;
    for (let i = 0; i < n; i++) { if (!alive[i]) continue; const k = i * 3, rx = P[k] - com[0], ry = P[k + 1] - com[1], rz = P[k + 2] - com[2], x = r00 * rx + r01 * ry + r02 * rz, y = r10 * rx + r11 * ry + r12 * rz, z = r20 * rx + r21 * ry + r22 * rz, mm = mass[i], d2 = x * x + y * y + z * z;
      ixx += mm * (d2 - x * x); iyy += mm * (d2 - y * y); izz += mm * (d2 - z * z); ixy -= mm * x * y; ixz -= mm * x * z; iyz -= mm * y * z; }
    const det = ixx * (iyy * izz - iyz * iyz) - ixy * (ixy * izz - iyz * ixz) + ixz * (ixy * iyz - iyy * ixz);
    if (ABS(det) > 1e-6) { const id = 1 / det;
      dW = [((iyy * izz - iyz * iyz) * Lx + (ixz * iyz - ixy * izz) * Ly + (ixy * iyz - ixz * iyy) * Lz) * id, ((ixz * iyz - ixy * izz) * Lx + (ixx * izz - ixz * ixz) * Ly + (ixy * ixz - ixx * iyz) * Lz) * id, ((ixy * iyz - ixz * iyy) * Lx + (ixy * ixz - ixx * iyz) * Ly + (ixx * iyy - ixy * ixy) * Lz) * id]; }
  }
  { const qx = f1.q[0], qy = f1.q[1], qz = f1.q[2], qw = f1.q[3], r00 = 1 - 2 * (qy * qy + qz * qz), r01 = 2 * (qx * qy - qz * qw), r02 = 2 * (qx * qz + qy * qw), r10 = 2 * (qx * qy + qz * qw), r11 = 1 - 2 * (qx * qx + qz * qz), r12 = 2 * (qy * qz - qx * qw), r20 = 2 * (qx * qz - qy * qw), r21 = 2 * (qy * qz + qx * qw), r22 = 1 - 2 * (qx * qx + qy * qy);
    const dm = ABS(dV[0]) + ABS(dV[1]) + ABS(dV[2]) + ABS(dW[0]) + ABS(dW[1]) + ABS(dW[2]);
    if (dm > 1e-9) for (let i = 0; i < n; i++) { if (!alive[i]) continue; const k = i * 3, rx = P[k] - com[0], ry = P[k + 1] - com[1], rz = P[k + 2] - com[2], x = r00 * rx + r01 * ry + r02 * rz, y = r10 * rx + r11 * ry + r12 * rz, z = r20 * rx + r21 * ry + r22 * rz;
      const ux = dV[0] + dW[1] * z - dW[2] * y, uy = dV[1] + dW[2] * x - dW[0] * z, uz = dV[2] + dW[0] * y - dW[1] * x;
      W[k] -= r00 * ux + r10 * uy + r20 * uz; W[k + 1] -= r01 * ux + r11 * uy + r21 * uz; W[k + 2] -= r02 * ux + r12 * uy + r22 * uz; } }
  // bookkeeping: NaN guard, activity flag, impact events
  let bad = 0; for (let i = 0; i < n * 3; i += 7) if (P[i] !== P[i]) { bad = 1; break; }
  if (bad) { this.nan++; this.reset(); this.ev.push({ t: 'nan' }); return { dV: [0, 0, 0], dW: [0, 0, 0] }; }
  this.maxW = SQ(maxW); this.dirty = this.maxW > .004 || anyBreak || ABS(Jx) + ABS(Jy) + ABS(Jz) > 1; this.time += dtJ;
  if (impBuf.length) { this.imp = impBuf.slice(); }
  return { dV, dW };
};
JB.Solver = Solver;

/* view helpers used by the page */
JB.compileTruck = function (o) { return JB.compile(JB.truckDef(), o); };
root.JB = JB; if (typeof module !== 'undefined' && module.exports) module.exports = JB;
})(typeof self !== 'undefined' ? self : (typeof globalThis !== 'undefined' ? globalThis : this));
