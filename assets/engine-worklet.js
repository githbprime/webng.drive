// Gavril D-Series 4.5L OHV V8: physically-structured engine synth for an AudioWorklet.
// Create the AudioContext with { sampleRate: 44100 } and load this with audioWorklet.addModule().
// Model: cross-plane crank (1-8-4-3-6-5-7-2, 90 deg apart) -> per-cylinder exhaust pulses into two bank
// pipes (standing-wave waveguides of different length = the uneven V8 burble) -> muffler -> cabin/outside blend.
// Plus intake roar, valvetrain tick, and combustion thump. Torque curve is a typical pushrod 4.5L shape
// (hand-fit, not a dyno measurement of any specific engine); swap the TQ table for measured data when you have it.
const TAU = Math.PI * 2;
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const CYL = [ 1, 5, 4, 2, 6, 3, 7, 8]; // Ford Windsor / Gavril V8 firing order
const BANK = [ 1, 0, 1, 1, 0, 1, 0, 0]; // 0 = left bank (5,6,7,8), 1 = right bank (1,2,3,4)
const TQ = [[400, .5], [900, .72], [1500, .9], [2500, 1], [3500, .97], [4500, .85], [5600, .66]]; // rpm, relative torque
const torque = r => {
  if (r <= TQ[0][0]) return TQ[0][1];
  for (let i = 1; i < TQ.length; i++) if (r <= TQ[i][0]) { const a = TQ[i - 1], b = TQ[i]; return a[1] + (b[1] - a[1]) * (r - a[0]) / (b[0] - a[0]); }
  return TQ[TQ.length - 1][1];
};

class Bq { // RBJ biquad
  constructor(t, f, q) { this.x1 = this.x2 = this.y1 = this.y2 = 0; this.set(t, f, q); }
  set(t, f, q) {
    const w = TAU * f / sampleRate, s = Math.sin(w), c = Math.cos(w), a = s / (2 * q); let b0, b1, b2;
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

class Pipe { // closed-at-manifold, open-at-tailpipe waveguide: odd harmonics at c/4L
  constructor(m) { this.n = Math.max(8, Math.round(m / 343 * sampleRate)); this.b = new Float32Array(this.n); this.i = 0; this.lp = 0; }
  p(x, k) {
    const y = this.b[this.i]; this.lp += (y - this.lp) * k;
    this.b[this.i] = x - .8 * this.lp; if (++this.i >= this.n) this.i = 0;
    return y + x * .4;
  }
}

class V8 extends AudioWorkletProcessor {
  constructor() {
    super();
    this.T = { rpm: 900, load: 0, on: 1, miss: 0, exh: 0, cab: 0, gain: 1 };
    this.port.onmessage = e => Object.assign(this.T, e.data);
    this.rpm = 900; this.load = 0; this.on = 0; this.cab = 0; this.c = 0; this.e = -1; this.ex = [0, 0]; this.vt = 0; this.dk = .99;
    this.cv = Array.from({ length: 9 }, () => .96 + Math.random() * .08);
    this.pipe = [ new Pipe( 1.15), new Pipe( 1.45)];
    this.ypipe = new Pipe( 2.2);
    this.mf0 = new Bq('lp', 650, .55);
    this.mf1 = new Bq('bp', 85, 1.8);
    this.hp = new Bq('hp', 32, .7);
    this.ib = new Bq('bp', 380, .8);   // Deeper, muted stock airbox intake
    this.vh = new Bq('hp', 2200, .7);
    this.th = new Bq('lp', 80, .9);
    this.cl = new Bq('lp', 1100, .6);
  }
  fire(e) {
    const T = this.T, cy = CYL[e], b = BANK[e], load = this.load, rpm = this.rpm;
    if (Math.random() < T.miss * .55) return; // damaged engine misfires
    const idle = clamp(( 1100 - rpm) / 500, 0, 1);
    let a = (.25 + .75 * load) * torque( rpm) * this.cv[ cy] * ( 1 + ( Math.random() - .5) * (.03 + .05 * idle));
    if ( load < .06 && rpm > 1600) a *= .22; 
    this.ex[ b] += a * 1.4;
    this.vt = .004 + .018 * rpm / 5600; // Quieter hydraulic lifters
  }
  process(_, outs) {
    const o = outs[0], L = o[0], R = o[1] || o[0], T = this.T, n = L.length, sr = sampleRate, rt = Math.max(T.rpm, 250);
    const dk = Math.exp(-1 / (sr * clamp(.028 * 60 / rt, .0003, .004))), k = .3 + .5 * clamp(T.exh, 0, 1), gx = T.gain * (1 + .5 * T.exh) * .6;
    for (let i = 0; i < n; i++) {
      this.rpm += (rt - this.rpm) * .002; this.load += (T.load - this.load) * .003; this.on += (T.on - this.on) * .0008; this.cab += (T.cab - this.cab) * .0004;
      this.c += this.rpm / 60 / sr / 2; if (this.c >= 1) this.c -= 1;
      const e = (this.c * 8) | 0; if (e !== this.e) { this.e = e; this.fire(e); }
      this.ex[0] *= dk; this.ex[1] *= dk; this.vt *= .996;
      const nz = Math.random() * 2 - 1;
      const pl = this.pipe[ 0].p( this.ex[ 0] * (.85 + .15 * nz), k * .7);
      const pr = this.pipe[ 1].p( this.ex[ 1] * (.85 + .15 * nz), k * .7);
      const ex = this.ypipe.p(( pl + pr) * .65, k); // Merges both banks into one stock exhaust;
      const m = this.hp.p(this.mf0.p(ex) + .6 * this.mf1.p(ex)), rn = this.rpm / 5600;
      const ins = this.ib.p(nz) * this.load * rn * rn * (.6 + .4 * Math.sin(TAU * this.c * 8)) * 2.2;
      const out = m * 1.1 + ins + this.vh.p(nz) * this.vt * 3, thump = this.th.p(this.ex[0] + this.ex[1]) * 2.2;
      const s = out + (this.cl.p(out) * .9 + thump * 1.2 - out) * this.cab, sd = (pl - pr) * .2, g = this.on * gx;
      L[i] = Math.tanh((s + sd) * g); R[i] = Math.tanh((s - sd) * g);
    }
    return true;
  }
}
registerProcessor('v8-engine', V8);
