// Configurable engine synth for an AudioWorklet (44,100 Hz AudioContext).
// Everything about the engine comes from the ENGINE object in index.html: cylinder count, firing order and angles, bank layout,
// exhaust pipe lengths per bank, muffler, intake, valvetrain and cabin mix, plus the torque table.
// Model: each firing event injects an exhaust pulse into its bank's pipe (a standing-wave waveguide whose length sets the pitch),
// the banks mix (crossover), pass the muffler, then blend between outside and cabin sound. Intake roar, valve tick and combustion thump are added.
const TAU = Math.PI * 2;
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));

const TQ = [
  [400, 0.45], [800, 0.68], [1500, 0.85], [2200, 0.96], [3000, 1.00],
  [3800, 0.95], [4500, 0.86], [5200, 0.72], [5600, 0.62]
];

const DEF = {
  cylinders: 8, dispScale: 0.92, idleLope: 0.22,
  pulse: { gain: 1.55, tau: 0.027, noise: 0.28 },
  pipes: [{ len: 2.25, loss: 0.32, fb: 0.80 }, { len: 2.55, loss: 0.32, fb: 0.80 }],
  crossover: 0.25, stereo: 0.20,
  muffler: { lpHz: 1150, lpQ: 0.60, resHz: 105, resQ: 2.4, resGain: 0.55 },
  hpHz: 28, intake: { gain: 1.9, bpHz: 490, q: 0.9 },
  valve: { gain: 3.1, hpHz: 2450 }, thump: { gain: 2.1, lpHz: 92 },
  cabin: { lpHz: 1250, body: 0.92, thump: 1.25 }, rasp: 0.45, master: 0.60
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
    this.T = { rpm: 900, load: 0, on: 1, miss: 0, exh: 0, cab: 0, gain: 1 };
    this.rpm = 900; this.load = 0; this.on = 0; this.cab = 0; this.c = 0; this.e = -1; this.vt = 0;
    this.configure({});
    this.port.onmessage = e => {
      const d = e.data;
      if (d.tq) { TQ.length = 0; for (const p of d.tq) TQ.push(p); }
      if (d.cfg) this.configure(d.cfg);
      for (const k of ['rpm', 'load', 'on', 'miss', 'exh', 'cab', 'gain']) if (k in d) this.T[k] = d[k];
    };
  }
  configure(c) {
    const C = this.C = merge(DEF, c), n = Math.max(1, C.cylinders | 0);
    C.pipes = (C.pipes && C.pipes.length ? C.pipes : DEF.pipes).map(p => ({ len: 2, loss: .3, fb: .8, ...p }));   // missing pipe fields fall back to defaults
    C.bankOf = C.bankOf || [];
    const fa = (C.fireAngles && C.fireAngles.length === n) ? C.fireAngles : Array.from({ length: n }, (_, i) => i * 720 / n);
    this.fr = fa.map(a => (((a % 720) + 720) % 720) / 720).sort((a, b) => a - b);
    this.order = (C.firingOrder && C.firingOrder.length === n) ? C.firingOrder : Array.from({ length: n }, (_, i) => i + 1);
    this.nb = Math.max(1, C.pipes.length);
    this.cv = Array.from({ length: n + 1 }, () => 1 - C.idleLope * .5 + Math.random() * C.idleLope);
    this.pipe = C.pipes.map(p => new Pipe(Math.max(.2, p.len), p.fb)); this.ex = new Float32Array(this.nb);
    const m = C.muffler;
    this.mf0 = new Bq('lp', m.lpHz, m.lpQ); this.mf1 = new Bq('bp', m.resHz, m.resQ); this.hp = new Bq('hp', C.hpHz, .7);
    this.ib = new Bq('bp', C.intake.bpHz, C.intake.q); this.vh = new Bq('hp', C.valve.hpHz, .7); this.th = new Bq('lp', C.thump.lpHz, .8); this.cl = new Bq('lp', C.cabin.lpHz, .6);
    this.e = -1;
  }
  fire(e) {
    const T = this.T, C = this.C, cyl = this.order[e % this.order.length], b = ((C.bankOf[cyl - 1] | 0) % this.nb + this.nb) % this.nb, load = this.load, rpm = this.rpm;
    if (Math.random() < T.miss * .55) return; // damaged engine misfires
    const idle = clamp((1500 - rpm) / 800, 0, 1);
    let a = (.22 + .78 * load) * torque(rpm) * (this.cv[cyl] || 1) * (1 + (Math.random() - .5) * (.1 + .25 * idle)) * C.dispScale;
    if (load < .06 && rpm > 1800) { a *= .3; if (Math.random() < .035) a *= 3; } // overrun burble and pops
    this.ex[b] += a * C.pulse.gain; this.vt = .012 + .05 * rpm / 5600;
  }
  process(_, outs) {
    const o = outs[0], L = o[0], R = o[1] || o[0], T = this.T, C = this.C, n = L.length, sr = sampleRate, rt = Math.max(T.rpm, 250), nb = this.nb, nf = this.fr.length;
    const dk = Math.exp(-1 / (sr * clamp(C.pulse.tau * 60 / rt, .0003, .004))), exh = clamp(T.exh, 0, 1), gx = T.gain * (1 + C.rasp * exh) * C.master, xo = C.crossover, nz0 = C.pulse.noise;
    if (!this.po || this.po.length !== nb) this.po = new Float32Array(nb); const po = this.po;
    for (let i = 0; i < n; i++) {
      this.rpm += (rt - this.rpm) * .002; this.load += (T.load - this.load) * .003; this.on += (T.on - this.on) * .0008; this.cab += (T.cab - this.cab) * .0004;
      this.c += this.rpm / 60 / sr / 2; if (this.c >= 1) this.c -= 1;
      let e = 0; while (e + 1 < nf && this.c >= this.fr[e + 1]) e++;
      if (e !== this.e) { this.e = e; this.fire(e); }
      const nz = Math.random() * 2 - 1;
      let sum = 0;
      for (let b = 0; b < nb; b++) {
        this.ex[b] *= dk;
        po[b] = this.pipe[b].p(this.ex[b] * (1 - nz0 + nz0 * nz), clamp(C.pipes[b].loss + C.rasp * exh, .02, .95));
        sum += po[b];
      }
      if (xo > 0) { const mean = sum / nb; sum = 0; for (let b = 0; b < nb; b++) { po[b] += (mean - po[b]) * xo; sum += po[b]; } }
      const m = this.hp.p(this.mf0.p(sum) + C.muffler.resGain * this.mf1.p(sum)), rn = this.rpm / 5600;
      const ins = this.ib.p(nz) * this.load * rn * rn * (.6 + .4 * Math.sin(TAU * this.c * nf)) * C.intake.gain;
      let ex2 = 0; for (let b = 0; b < nb; b++) ex2 += this.ex[b];
      const out = m * 1.1 + ins + this.vh.p(nz) * this.vt * C.valve.gain, thump = this.th.p(ex2) * C.thump.gain;
      const s = out + (this.cl.p(out) * C.cabin.body + thump * C.cabin.thump - out) * this.cab, sd = (po[0] - (nb > 1 ? po[1] : 0)) * C.stereo, g = this.on * gx;
      L[i] = Math.tanh((s + sd) * g); R[i] = Math.tanh((s - sd) * g);
    }
    return true;
  }
}
registerProcessor('v8-engine', Engine);
