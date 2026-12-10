// Configurable engine synth for an AudioWorklet (44,100 Hz AudioContext).
// Everything about the engine comes from the ENGINE object in index.html: cylinder count, firing order and angles, bank layout,
// exhaust pipe lengths per bank, muffler, intake, valvetrain and cabin mix, redline, plus the torque table.
// Model: each firing event injects an exhaust pulse into its bank's pipe (a standing-wave waveguide whose length sets the pitch),
// the banks mix (crossover), pass the muffler, then blend between outside and cabin sound. Intake roar, valve tick and combustion thump are added.
// Time scale (slow motion): the whole synth runs at `ts` internal samples per output sample and is linearly resampled,
// so pitch, pipe resonance and filters all drop together like a slowed recording.
// v2: intake noise and valve tick are now pulse-synced envelopes (they used to hiss continuously, which sounded like blowing into a microphone).
const TAU = Math.PI * 2;
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const TQ = [[400, .5], [900, .72], [1500, .9], [2500, 1], [3500, .97], [4500, .85], [5600, .66]]; // replaced by the {tq} message
const torque = r => {
  if (r <= TQ[0][0]) return TQ[0][1];
  for (let i = 1; i < TQ.length; i++) if (r <= TQ[i][0]) { const a = TQ[i - 1], b = TQ[i]; return a[1] + (b[1] - a[1]) * (r - a[0]) / (b[0] - a[0]); }
  return TQ[TQ.length - 1][1];
};
const DEF = {
  cylinders: 8, firingOrder: [1, 8, 4, 3, 6, 5, 7, 2], bankOf: [0, 1, 0, 1, 0, 1, 0, 1], fireAngles: null, dispScale: 1, idleLope: .25, redline: 5600,
  pulse: { gain: 1.6, tau: .028, noise: .3 },
  pipes: [{ len: 2.1, loss: .3, fb: .8 }, { len: 2.45, loss: .3, fb: .8 }], crossover: 0, stereo: .2,
  muffler: { lpHz: 1300, lpQ: .6, resHz: 110, resQ: 2.5, resGain: .6 }, hpHz: 28,
  intake: { gain: .9, bpHz: 380, q: 1.6 }, valve: { gain: 3, hpHz: 2500 }, thump: { gain: 2.2, lpHz: 95 },
  cabin: { lpHz: 1400, body: .9, thump: 1.2 }, rasp: .5, master: .6
};
const merge = (a, b) => {
  const o = Array.isArray(a) ? a.slice() : { ...a };
  for (const k in b) { const v = b[k]; o[k] = v && typeof v === 'object' && !Array.isArray(v) && a[k] && typeof a[k] === 'object' && !Array.isArray(a[k]) ? merge(a[k], v) : v; }
  return o;
};

class Bq { // RBJ biquad
  constructor(t, f, q) { this.x1 = this.x2 = this.y1 = this.y2 = 0; this.set(t, f, q); }
  set(t, f, q) {
    const w = TAU * clamp(f, 5, sampleRate * .45) / sampleRate, s = Math.sin(w), c = Math.cos(w), a = s / (2 * Math.max(.1, q)); let b0, b1, b2;
    if (t === 'lp') { b0 = (1 - c) / 2; b1 = 1 - c; b2 = b0; }
    else if (t === 'hp') { b0 = (1 + c) / 2; b1 = -(1 + c); b2 = b0; }
    else { b0 = a; b1 = 0; b2 = -a; }
    const a0 = 1 + a; this.b0 = b0 / a0; this.b1 = b1 / a0; this.b2 = b2 / a0; this.a1 = -2 * c / a0; this.a2 = (1 - a) / a0;
  }
  p(x) {
    const y = this.b0 * x + this.b1 * this.x1 + this.b2 * this.x2 - this.a1 * this.y1 - this.a2 * this.y2;
    this.x2 = this.x1; this.x1 = x; this.y2 = this.y1; this.y1 = y; return y;
  }
}

class Pipe { // closed at the valve, open at the tailpipe: odd harmonics at c / 4L
  constructor(m, fb) { this.n = Math.max(8, Math.round(m / 343 * sampleRate)); this.b = new Float32Array(this.n); this.i = 0; this.lp = 0; this.fb = fb; }
  p(x, k) {
    const y = this.b[this.i]; this.lp += (y - this.lp) * k;
    this.b[this.i] = x - this.fb * this.lp; if (++this.i >= this.n) this.i = 0;
    return y + x * .4;
  }
}

class Engine extends AudioWorkletProcessor {
  constructor() {
    super();
    this.T = { rpm: 900, load: 0, on: 1, miss: 0, exh: 0, cab: 0, gain: 1, ts: 1 };
    this.rpm = 900; this.load = 0; this.on = 0; this.cab = 0; this.c = 0; this.e = -1; this.vt = 0; this.ie = 0;
    this.ts = 1; this.sph = 0; this.pL = 0; this.pR = 0; this.cL = 0; this.cR = 0;
    this.configure({});
    this.port.onmessage = e => {
      const d = e.data;
      if (d.tq) { TQ.length = 0; for (const p of d.tq) TQ.push(p); }
      if (d.cfg) this.configure(d.cfg);
      for (const k of ['rpm', 'load', 'on', 'miss', 'exh', 'cab', 'gain', 'ts']) if (k in d) this.T[k] = d[k];
    };
  }
  configure(c) {
    const C = this.C = merge(DEF, c), n = Math.max(1, C.cylinders | 0);
    C.pipes = (C.pipes && C.pipes.length ? C.pipes : DEF.pipes).map(p => ({ len: 2, loss: .3, fb: .8, ...p }));   // missing pipe fields fall back to defaults
    C.bankOf = C.bankOf || [];
    C.redline = Math.max(1000, C.redline || 5600);
    const fa = (C.fireAngles && C.fireAngles.length === n) ? C.fireAngles : Array.from({ length: n }, (_, i) => i * 720 / n);
    this.fr = fa.map(a => (((a % 720) + 720) % 720) / 720).sort((a, b) => a - b);
    this.order = (C.firingOrder && C.firingOrder.length === n) ? C.firingOrder : Array.from({ length: n }, (_, i) => i + 1);
    this.nb = Math.max(1, C.pipes.length);
    this.cv = Array.from({ length: n + 1 }, () => 1 - C.idleLope * .5 + Math.random() * C.idleLope);
    this.pipe = C.pipes.map(p => new Pipe(Math.max(.2, p.len), p.fb)); this.ex = new Float32Array(this.nb); this.po = new Float32Array(this.nb);
    const m = C.muffler;
    this.mf0 = new Bq('lp', m.lpHz, m.lpQ); this.mf1 = new Bq('bp', m.resHz, m.resQ); this.hp = new Bq('hp', C.hpHz, .7);
    this.ib = new Bq('bp', C.intake.bpHz, C.intake.q); this.vh = new Bq('hp', C.valve.hpHz, .7); this.th = new Bq('lp', C.thump.lpHz, .8); this.cl = new Bq('lp', C.cabin.lpHz, .6);
    this.e = -1;
  }
  fire(e) {
    const T = this.T, C = this.C, cyl = this.order[e % this.order.length], b = ((C.bankOf[cyl - 1] | 0) % this.nb + this.nb) % this.nb, load = this.load, rpm = this.rpm;
    if (Math.random() < T.miss * .55) return; // damaged engine misfires
    const idle = clamp((1500 - rpm) / 800, 0, 1), rn = rpm / C.redline;
    let a = (.22 + .78 * load) * torque(rpm) * (this.cv[cyl] || 1) * (1 + (Math.random() - .5) * (.1 + .25 * idle)) * C.dispScale;
    if (load < .06 && rpm > 1800) { a *= .3; if (Math.random() < .035) a *= 3; } // overrun burble and pops
    this.ex[b] += a * C.pulse.gain;
    this.vt = .02 + .09 * rn;                                  // valve tick: short burst per firing, decays in ~1.5 ms
    this.ie = Math.max(this.ie, .35 + .65 * load);             // intake pulse: swells with load, decays within the firing interval
  }
  prep() { // per-block constants
    const T = this.T, C = this.C, sr = sampleRate, rt = Math.max(T.rpm, 250), nf = this.fr.length;
    this.rt = rt; this.exh = clamp(T.exh, 0, 1); this.gx = T.gain * (1 + C.rasp * this.exh) * C.master;
    this.dk = Math.exp(-1 / (sr * clamp(C.pulse.tau * 60 / rt, .0003, .004)));
    this.vd = Math.exp(-1 / (sr * .0015));
    this.ied = Math.exp(-1 / (sr * Math.max(.0012, .8 * 120 / (rt * nf))));   // firing interval = 120 / (rpm * cylinders)
  }
  step() { // one internal sample -> this.cL, this.cR
    const T = this.T, C = this.C, sr = sampleRate, nb = this.nb, nf = this.fr.length, xo = C.crossover, nz0 = C.pulse.noise, po = this.po, rt = this.rt, exh = this.exh;
    this.rpm += (rt - this.rpm) * .002; this.load += (T.load - this.load) * .003; this.on += (T.on - this.on) * .0008; this.cab += (T.cab - this.cab) * .0004;
    this.c += this.rpm / 60 / sr / 2; if (this.c >= 1) this.c -= 1;
    let e = 0; while (e + 1 < nf && this.c >= this.fr[e + 1]) e++;
    if (e !== this.e) { this.e = e; this.fire(e); }
    this.vt *= this.vd; this.ie *= this.ied;
    const nz = Math.random() * 2 - 1;
    let sum = 0;
    for (let b = 0; b < nb; b++) {
      this.ex[b] *= this.dk;
      po[b] = this.pipe[b].p(this.ex[b] * (1 - nz0 + nz0 * nz), clamp(C.pipes[b].loss + C.rasp * exh, .02, .95));
      sum += po[b];
    }
    if (xo > 0) { const mean = sum / nb; sum = 0; for (let b = 0; b < nb; b++) { po[b] += (mean - po[b]) * xo; sum += po[b]; } }
    const m = this.hp.p(this.mf0.p(sum) + C.muffler.resGain * this.mf1.p(sum)), rn = this.rpm / C.redline;
    const ins = this.ib.p(nz) * this.ie * this.load * rn * rn * C.intake.gain;
    let ex2 = 0; for (let b = 0; b < nb; b++) ex2 += this.ex[b];
    const out = m * 1.1 + ins + this.vh.p(nz) * this.vt * C.valve.gain, thump = this.th.p(ex2) * C.thump.gain;
    const s = out + (this.cl.p(out) * C.cabin.body + thump * C.cabin.thump - out) * this.cab, sd = (po[0] - (nb > 1 ? po[1] : 0)) * C.stereo, g = this.on * this.gx;
    const drive = 1 + (1 - this.ts) * .9;   // slow motion: a little extra saturation, the sound gets heavier and dirtier
    this.cL = Math.tanh((s + sd) * g * drive); this.cR = Math.tanh((s - sd) * g * drive);
  }
  process(_, outs) {
    const o = outs[0], L = o[0], R = o[1] || o[0], n = L.length, tts = clamp(this.T.ts, .05, 1);
    this.prep();
    for (let i = 0; i < n; i++) {
      this.ts += (tts - this.ts) * .0004;
      this.sph += this.ts;
      while (this.sph >= 1) { this.sph -= 1; this.pL = this.cL; this.pR = this.cR; this.step(); }
      L[i] = this.pL + (this.cL - this.pL) * this.sph;
      R[i] = this.pR + (this.cR - this.pR) * this.sph;
    }
    return true;
  }
}
registerProcessor('v8-engine', Engine);
