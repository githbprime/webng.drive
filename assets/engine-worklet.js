// WebNG.drive — Real-time Thermodynamic & Acoustic Engine Synth (AudioWorkletProcessor)
// Drop-in replacement for the 'v8-engine' processor, porting the core simulation & DSP architecture
// of AngeTheGreat's engine-sim (CombustionChamber, GasSystem, Intake, ExhaustSystem, Camshaft,
// DerivativeFilter, FeedbackCombFilter, ConvolutionFilter, LevelingFilter, LowPassFilter).
//
// Plug-and-play compatibility:
//   - Preserves processor name 'v8-engine' and all existing port.onmessage keys:
//     { cfg, tq, rpm, load, on, miss, exh, cab, gain, ts }
//   - Optional zero-copy SharedArrayBuffer telemetry:
//     port.postMessage({ sab: sharedArrayBuffer, sabOffset: 0, sabMap: { rpm: 0, load: 1, ... } })
//   - Optional real engine-sim WAV impulse response (e.g. smooth_39.wav):
//     port.postMessage({ ir: float32Array })
//   - Easy per-car engine swapping via { cfg: { preset: 'i4', ...overrides } } or full physical cfg.

const TAU = Math.PI * 2;
const R_GAS = 8.314462618;       // J / (mol * K)
const M_AIR = 0.02897;           // kg / mol
const P_ATM = 101325.0;          // Pa
const T_ATM = 298.15;            // K
const GAMMA = 1.33;              // Effective polytropic exponent for hot cylinder gas
const CV_GAS = 25.2;             // J / (mol * K)
const FUEL_ENERGY_MOL = 46000.0; // Effective J released per mol of stoichiometric air burned
const C_EXHAUST = 520.0;         // Speed of sound in hot exhaust gas (m/s)
const C_AIR = 343.0;             // Speed of sound in ambient air (m/s)

const clamp = (x, a, b) => (x < a ? a : x > b ? b : x);

// Torque/breathing table (replaced dynamically by { tq } message from WebNG)
const TQ = [[400, 0.5], [900, 0.72], [1500, 0.9], [2500, 1.0], [3500, 0.97], [4500, 0.85], [5600, 0.66]];
function sampleTorque(r) {
  if (r <= TQ[0][0]) return TQ[0][1];
  for (let i = 1; i < TQ.length; i++) {
    if (r <= TQ[i][0]) {
      const a = TQ[i - 1], b = TQ[i];
      return a[1] + (b[1] - a[1]) * (r - a[0]) / Math.max(1e-6, b[0] - a[0]);
    }
  }
  return TQ[TQ.length - 1][1];
}

// Default SharedArrayBuffer Float32 index layout (override via sabMap)
const DEFAULT_SAB_MAP = {
  rpm: 0, load: 1, on: 2, miss: 3, exh: 4, cab: 5, gain: 6, ts: 7, flags: 8
};

// Base defaults (100% superset of original WebNG DEF + engine-sim physical parameters)
const DEF = {
  // WebNG-compatible top-level config
  cylinders: 8,
  firingOrder: [1, 8, 4, 3, 6, 5, 7, 2],
  bankOf: [0, 1, 0, 1, 0, 1, 0, 1],
  fireAngles: null,
  dispScale: 1.0,
  idleLope: 0.25,
  redline: 5600,
  pulse: { gain: 1.6, tau: 0.028, noise: 0.3 },
  pipes: [{ len: 2.1, loss: 0.3, fb: 0.8 }, { len: 2.45, loss: 0.3, fb: 0.8 }],
  crossover: 0.08,
  stereo: 0.24,
  muffler: { lpHz: 1450, lpQ: 0.65, resHz: 112, resQ: 2.4, resGain: 0.55 },
  hpHz: 26,
  intake: { gain: 0.95, bpHz: 390, q: 1.5, plenumScale: 0.85, runnerFlow: 1.0 },
  valve: { gain: 2.2, hpHz: 2600 },
  thump: { gain: 2.0, lpHz: 95 },
  cabin: { lpHz: 1400, body: 0.9, thump: 1.25 },
  rasp: 0.55,
  master: 0.65,

  // engine-sim physical geometry & valvetrain parameters (all optional; auto-derived if omitted)
  bore: 0.1016,             // m (4.00" classic 5.7L V8)
  stroke: 0.0884,           // m (3.48")
  rodLength: 0.1448,        // m (5.70")
  compressionRatio: 9.5,
  intakeValveDia: 0.049,    // m
  exhaustValveDia: 0.039,   // m
  primaryLengths: null,     // optional per-cylinder header primary tube lengths in meters
  cam: {
    intakeCenterDeg: 108,   // ATDC intake stroke
    intakeDurationDeg: 226, // crank degrees
    intakeLift: 0.0118,     // m
    exhaustCenterDeg: 610,  // 110 deg BTDC overlap
    exhaustDurationDeg: 232,
    exhaustLift: 0.0114,
    ramp: 1.55              // lobe smoothness exponent
  },
  ignition: {
    idleAdvanceDeg: 12,
    maxAdvanceDeg: 34,
    burnDurationDeg: 52
  },
  dsp: {
    derivMix: 0.34,         // DerivativeFilter acoustic radiation blend
    convMix: 0.72,          // ConvolutionFilter wet blend
    irTaps: 96,             // Default procedural IR length (up to 256 for custom WAV IRs)
    irBright: 0.45,
    levelTarget: 0.36,      // LevelingFilter target amplitude
    levelFloor: 0.065,      // Noise floor guard so idle stays full without boosting silence
    levelAttack: 0.012,
    levelRelease: 0.00018
  }
};

// Built-in engine presets for quick per-car swapping: { cfg: { preset: 'i4', ... } }
const PRESETS = {
  v8_crossplane: {
    cylinders: 8,
    firingOrder: [1, 8, 4, 3, 6, 5, 7, 2],
    bankOf: [0, 1, 0, 1, 0, 1, 0, 1],
    fireAngles: [0, 90, 180, 270, 360, 450, 540, 630],
    bore: 0.1016, stroke: 0.0884, rodLength: 0.1448, compressionRatio: 9.5,
    redline: 5600, idleLope: 0.28, crossover: 0.08,
    primaryLengths: [0.68, 0.72, 0.58, 0.62, 0.54, 0.58, 0.48, 0.52],
    pipes: [{ len: 2.15, loss: 0.28, fb: 0.80 }, { len: 2.42, loss: 0.28, fb: 0.80 }],
    cam: { intakeCenterDeg: 108, intakeDurationDeg: 228, intakeLift: 0.012, exhaustCenterDeg: 610, exhaustDurationDeg: 234, exhaustLift: 0.0115, ramp: 1.5 },
    muffler: { lpHz: 1450, lpQ: 0.65, resHz: 110, resQ: 2.4, resGain: 0.55 },
    intake: { gain: 0.95, bpHz: 360, q: 1.5 }
  },
  v8_flatplane: {
    cylinders: 8,
    firingOrder: [1, 8, 3, 6, 4, 5, 2, 7],
    bankOf: [0, 1, 0, 1, 0, 1, 0, 1],
    fireAngles: [0, 90, 180, 270, 360, 450, 540, 630],
    bore: 0.094, stroke: 0.081, rodLength: 0.142, compressionRatio: 12.2,
    redline: 8800, idleLope: 0.18, crossover: 0.35,
    primaryLengths: [0.52, 0.52, 0.51, 0.51, 0.52, 0.52, 0.53, 0.53],
    pipes: [{ len: 1.55, loss: 0.22, fb: 0.82 }, { len: 1.58, loss: 0.22, fb: 0.82 }],
    cam: { intakeCenterDeg: 104, intakeDurationDeg: 262, intakeLift: 0.0128, exhaustCenterDeg: 616, exhaustDurationDeg: 258, exhaustLift: 0.0122, ramp: 1.35 },
    muffler: { lpHz: 2600, lpQ: 0.75, resHz: 185, resQ: 2.2, resGain: 0.45 },
    intake: { gain: 1.15, bpHz: 540, q: 1.7 }
  },
  i4: {
    cylinders: 4,
    firingOrder: [1, 3, 4, 2],
    bankOf: [0, 0, 0, 0],
    fireAngles: [0, 180, 360, 540],
    bore: 0.081, stroke: 0.0872, rodLength: 0.138, compressionRatio: 10.6,
    redline: 8000, idleLope: 0.12, crossover: 0.0, stereo: 0.08,
    primaryLengths: [0.56, 0.50, 0.50, 0.56],
    pipes: [{ len: 1.85, loss: 0.26, fb: 0.78 }],
    cam: { intakeCenterDeg: 106, intakeDurationDeg: 244, intakeLift: 0.0112, exhaustCenterDeg: 614, exhaustDurationDeg: 240, exhaustLift: 0.0106, ramp: 1.45 },
    muffler: { lpHz: 2100, lpQ: 0.7, resHz: 155, resQ: 2.6, resGain: 0.55 },
    intake: { gain: 1.1, bpHz: 480, q: 1.8 }
  },
  boxer4: {
    cylinders: 4,
    firingOrder: [1, 3, 2, 4],
    bankOf: [0, 1, 0, 1],
    fireAngles: [0, 180, 360, 540],
    bore: 0.0995, stroke: 0.079, rodLength: 0.1305, compressionRatio: 8.8,
    redline: 7000, idleLope: 0.22, crossover: 0.65, stereo: 0.15,
    // Unequal-length headers create the signature Boxer rumble
    primaryLengths: [0.42, 0.88, 0.46, 0.92],
    pipes: [{ len: 1.95, loss: 0.27, fb: 0.81 }, { len: 2.25, loss: 0.27, fb: 0.81 }],
    cam: { intakeCenterDeg: 108, intakeDurationDeg: 238, intakeLift: 0.0108, exhaustCenterDeg: 612, exhaustDurationDeg: 238, exhaustLift: 0.0104, ramp: 1.5 },
    muffler: { lpHz: 1650, lpQ: 0.65, resHz: 118, resQ: 2.8, resGain: 0.62 },
    intake: { gain: 0.9, bpHz: 420, q: 1.6 }
  },
  i6: {
    cylinders: 6,
    firingOrder: [1, 5, 3, 6, 2, 4],
    bankOf: [0, 0, 0, 0, 0, 0],
    fireAngles: [0, 120, 240, 360, 480, 600],
    bore: 0.084, stroke: 0.0896, rodLength: 0.145, compressionRatio: 10.5,
    redline: 7400, idleLope: 0.08, crossover: 0.0, stereo: 0.1,
    primaryLengths: [0.64, 0.60, 0.56, 0.56, 0.60, 0.64],
    pipes: [{ len: 2.1, loss: 0.24, fb: 0.81 }],
    cam: { intakeCenterDeg: 106, intakeDurationDeg: 242, intakeLift: 0.011, exhaustCenterDeg: 614, exhaustDurationDeg: 240, exhaustLift: 0.0105, ramp: 1.45 },
    muffler: { lpHz: 2250, lpQ: 0.7, resHz: 148, resQ: 2.4, resGain: 0.5 },
    intake: { gain: 1.15, bpHz: 510, q: 1.7 }
  },
  v6: {
    cylinders: 6,
    firingOrder: [1, 2, 3, 4, 5, 6],
    bankOf: [0, 1, 0, 1, 0, 1],
    fireAngles: [0, 120, 240, 360, 480, 600],
    bore: 0.0955, stroke: 0.0814, rodLength: 0.144, compressionRatio: 10.8,
    redline: 7200, idleLope: 0.14, crossover: 0.35, stereo: 0.18,
    primaryLengths: [0.56, 0.58, 0.52, 0.54, 0.48, 0.50],
    pipes: [{ len: 1.9, loss: 0.26, fb: 0.80 }, { len: 2.02, loss: 0.26, fb: 0.80 }],
    cam: { intakeCenterDeg: 106, intakeDurationDeg: 240, intakeLift: 0.0112, exhaustCenterDeg: 614, exhaustDurationDeg: 238, exhaustLift: 0.0108, ramp: 1.48 },
    muffler: { lpHz: 2050, lpQ: 0.68, resHz: 142, resQ: 2.5, resGain: 0.55 },
    intake: { gain: 1.05, bpHz: 460, q: 1.6 }
  },
  v10: {
    cylinders: 10,
    firingOrder: [1, 6, 5, 10, 2, 7, 3, 8, 4, 9],
    bankOf: [0, 0, 0, 0, 0, 1, 1, 1, 1, 1],
    fireAngles: [0, 54, 144, 198, 288, 342, 432, 486, 576, 630],
    bore: 0.0845, stroke: 0.0928, rodLength: 0.154, compressionRatio: 12.5,
    redline: 8700, idleLope: 0.16, crossover: 0.42, stereo: 0.22,
    primaryLengths: [0.54, 0.52, 0.50, 0.52, 0.54, 0.55, 0.53, 0.51, 0.53, 0.55],
    pipes: [{ len: 1.52, loss: 0.22, fb: 0.83 }, { len: 1.56, loss: 0.22, fb: 0.83 }],
    cam: { intakeCenterDeg: 103, intakeDurationDeg: 266, intakeLift: 0.0124, exhaustCenterDeg: 617, exhaustDurationDeg: 262, exhaustLift: 0.0118, ramp: 1.35 },
    muffler: { lpHz: 2900, lpQ: 0.78, resHz: 210, resQ: 2.1, resGain: 0.45 },
    intake: { gain: 1.2, bpHz: 600, q: 1.8 }
  },
  v12: {
    cylinders: 12,
    firingOrder: [1, 7, 5, 11, 3, 9, 6, 12, 2, 8, 4, 10],
    bankOf: [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1],
    fireAngles: [0, 60, 120, 180, 240, 300, 360, 420, 480, 540, 600, 660],
    bore: 0.089, stroke: 0.0752, rodLength: 0.145, compressionRatio: 11.8,
    redline: 8400, idleLope: 0.08, crossover: 0.45, stereo: 0.2,
    primaryLengths: [0.56, 0.54, 0.52, 0.52, 0.54, 0.56, 0.56, 0.54, 0.52, 0.52, 0.54, 0.56],
    pipes: [{ len: 1.68, loss: 0.22, fb: 0.82 }, { len: 1.72, loss: 0.22, fb: 0.82 }],
    cam: { intakeCenterDeg: 105, intakeDurationDeg: 258, intakeLift: 0.012, exhaustCenterDeg: 615, exhaustDurationDeg: 254, exhaustLift: 0.0114, ramp: 1.4 },
    muffler: { lpHz: 2800, lpQ: 0.72, resHz: 195, resQ: 2.1, resGain: 0.45 },
    intake: { gain: 1.15, bpHz: 580, q: 1.7 }
  }
};

function merge(a, b) {
  const o = Array.isArray(a) ? a.slice() : { ...a };
  for (const k in b) {
    const v = b[k];
    o[k] = (v && typeof v === 'object' && !Array.isArray(v) && a[k] && typeof a[k] === 'object' && !Array.isArray(a[k]))
      ? merge(a[k], v)
      : v;
  }
  return o;
}

// Fast xorshift32 PRNG (deterministic, zero-GC in audio thread)
class FastRng {
  constructor(seed = 0x9e3779b9) { this.s = seed | 0 || 1; }
  next() {
    let x = this.s;
    x ^= x << 13; x ^= x >>> 17; x ^= x << 5;
    this.s = x;
    return ((x >>> 0) * 2.3283064365386963e-10); // [0, 1)
  }
  bi() { return this.next() * 2.0 - 1.0; }
}

// RBJ Biquad Filter
class Biquad {
  constructor(type, freq, q) {
    this.x1 = this.x2 = this.y1 = this.y2 = 0;
    this.set(type, freq, q);
  }
  set(type, freq, q) {
    const w = TAU * clamp(freq, 5, sampleRate * 0.45) / sampleRate;
    const s = Math.sin(w), c = Math.cos(w), a = s / (2 * Math.max(0.1, q));
    let b0, b1, b2;
    if (type === 'lp') { b0 = (1 - c) * 0.5; b1 = 1 - c; b2 = b0; }
    else if (type === 'hp') { b0 = (1 + c) * 0.5; b1 = -(1 + c); b2 = b0; }
    else { b0 = a; b1 = 0; b2 = -a; }
    const a0 = 1 + a;
    this.b0 = b0 / a0; this.b1 = b1 / a0; this.b2 = b2 / a0;
    this.a1 = -2 * c / a0; this.a2 = (1 - a) / a0;
  }
  process(x) {
    const y = this.b0 * x + this.b1 * this.x1 + this.b2 * this.x2 - this.a1 * this.y1 - this.a2 * this.y2;
    this.x2 = this.x1; this.x1 = x; this.y2 = this.y1; this.y1 = y;
    return y;
  }
}

// Delay line for primary exhaust runners (in hot exhaust gas)
class DelayLine {
  constructor(lengthMeters, speedOfSound) {
    this.n = Math.max(2, Math.round((lengthMeters / speedOfSound) * sampleRate));
    this.buf = new Float32Array(this.n);
    this.idx = 0;
    this.lp = 0;
  }
  process(x, damp) {
    const y = this.buf[this.idx];
    this.lp += (y - this.lp) * damp;
    this.buf[this.idx] = x;
    if (++this.idx >= this.n) this.idx = 0;
    return this.lp;
  }
}

// Port of engine-sim FeedbackCombFilter (standing-wave exhaust waveguide)
class FeedbackCombFilter {
  constructor(lengthMeters, fb) {
    this.n = Math.max(8, Math.round((lengthMeters / C_AIR) * sampleRate));
    this.buf = new Float32Array(this.n);
    this.idx = 0;
    this.lp = 0;
    this.fb = clamp(fb, 0, 0.96);
  }
  process(x, damp) {
    const y = this.buf[this.idx];
    this.lp += (y - this.lp) * damp;
    // Closed-open tube reflection inverts pressure wave at the open tailpipe
    this.buf[this.idx] = x - this.fb * this.lp;
    if (++this.idx >= this.n) this.idx = 0;
    return y + x * 0.42;
  }
}

// Port of engine-sim ConvolutionFilter (compact FIR ring buffer)
// Ships with a procedural smooth_39-inspired tailpipe/muffler IR and accepts real WAV IRs via { ir }.
class ConvolutionFilter {
  constructor(maxTaps = 256) {
    this.maxTaps = maxTaps;
    this.buf = new Float32Array(maxTaps);
    this.ir = new Float32Array(maxTaps);
    this.len = 96;
    this.idx = 0;
    this.buildProceduralIR(96, 0.45);
  }
  buildProceduralIR(taps, brightness) {
    const n = clamp(taps | 0, 16, this.maxTaps);
    this.len = n;
    this.ir.fill(0);
    let energy = 0;
    const sr = sampleRate;
    for (let i = 0; i < n; i++) {
      const t = i / sr;
      // Smooth onset + damped multi-mode exhaust/tailpipe body response (similar to smooth_39.wav)
      const env = Math.exp(-t * (1450 - 450 * brightness));
      const direct = (i === 0 ? 0.55 : i === 1 ? 0.35 : i === 2 ? 0.14 : 0);
      const body =
        0.34 * Math.sin(TAU * 235 * t + 0.2) +
        0.22 * Math.sin(TAU * 580 * t + 1.1) +
        0.15 * Math.sin(TAU * 1240 * t + 2.3) * (0.5 + brightness) +
        0.09 * Math.cos(TAU * 2150 * t) * brightness;
      const v = direct + body * env * 0.42;
      this.ir[i] = v;
      energy += v * v;
    }
    const norm = 1.0 / Math.max(1e-5, Math.sqrt(energy));
    for (let i = 0; i < n; i++) this.ir[i] *= norm;
  }
  loadIR(samples) {
    if (!samples || !samples.length) return;
    const n = Math.min(samples.length, this.maxTaps);
    this.len = n;
    this.ir.fill(0);
    let energy = 0;
    for (let i = 0; i < n; i++) {
      const v = Number.isFinite(samples[i]) ? samples[i] : 0;
      this.ir[i] = v;
      energy += v * v;
    }
    const norm = 1.0 / Math.max(1e-5, Math.sqrt(energy));
    for (let i = 0; i < n; i++) this.ir[i] *= norm;
    this.buf.fill(0);
  }
  process(x) {
    const buf = this.buf, ir = this.ir, len = this.len, cap = this.maxTaps;
    let wi = this.idx;
    buf[wi] = x;
    let acc = 0;
    let ri = wi;
    for (let k = 0; k < len; k++) {
      acc += buf[ri] * ir[k];
      if (--ri < 0) ri = cap - 1;
    }
    if (++wi >= cap) wi = 0;
    this.idx = wi;
    return acc;
  }
}

// Port of engine-sim LevelingFilter (fast-attack / slow-release RMS/peak normalizer)
class LevelingFilter {
  constructor(target = 0.36, floor = 0.065, attack = 0.012, release = 0.00018) {
    this.target = target;
    this.floor = floor;
    this.attack = attack;
    this.release = release;
    this.peak = floor;
  }
  set(target, floor, attack, release) {
    this.target = target; this.floor = floor; this.attack = attack; this.release = release;
  }
  gainFor(absSample) {
    const rate = absSample > this.peak ? this.attack : this.release;
    this.peak += (absSample - this.peak) * rate;
    if (this.peak < this.floor) this.peak = this.floor;
    return this.target / this.peak;
  }
}

// Build 720-degree (1 deg resolution) cam lobe lift table (meters)
function buildCamLUT(centerDeg, durationDeg, maxLift, ramp) {
  const lut = new Float32Array(721);
  const half = Math.max(10, durationDeg * 0.5);
  for (let d = 0; d < 720; d++) {
    let diff = ((d - centerDeg) % 720 + 1080) % 720 - 360;
    const ad = Math.abs(diff);
    if (ad < half) {
      const u = 0.5 * (1.0 + Math.cos(Math.PI * ad / half));
      lut[d] = maxLift * Math.pow(u, ramp);
    } else {
      lut[d] = 0;
    }
  }
  lut[720] = lut[0];
  return lut;
}

// Build 720-degree exact slider-crank cylinder volume LUT (m^3)
function buildVolumeLUT(bore, stroke, rodLength, cr) {
  const lut = new Float32Array(721);
  const r = stroke * 0.5;
  const L = Math.max(rodLength, r * 1.45);
  const area = Math.PI * (bore * 0.5) * (bore * 0.5);
  const vd = area * stroke;
  const vc = vd / Math.max(2.0, cr - 1.0);
  for (let d = 0; d < 720; d++) {
    const rad = d * (Math.PI / 180);
    const s = r * (1.0 - Math.cos(rad)) + L - Math.sqrt(Math.max(1e-9, L * L - (r * Math.sin(rad)) ** 2));
    lut[d] = vc + area * s;
  }
  lut[720] = lut[0];
  return { lut, vd, vc, vmax: vc + vd };
}

function sampleLUT720(lut, deg) {
  const idx = deg | 0;
  const frac = deg - idx;
  return lut[idx] + (lut[idx + 1] - lut[idx]) * frac;
}

// Compressible choked orifice flow (mol transferred from A -> B during dt)
// Analytically clamped against pressure-equalization delta to guarantee unconditional stability.
function orificeFlow(pA, tA, vA, nA, pB, tB, vB, nB, cdArea, dt) {
  const dP = pA - pB;
  if (cdArea <= 1e-10 || (dP > -1e-2 && dP < 1e-2)) return 0;
  const pos = dP > 0;
  const pUp = pos ? pA : pB;
  const tUp = pos ? tA : tB;
  const nUp = pos ? nA : nB;
  const adP = pos ? dP : -dP;
  // Subsonic / choked flow cap (critical pressure ratio ~0.528 for gamma ~1.33)
  const effDP = adP < 0.472 * pUp ? adP : 0.472 * pUp;
  const invMRT = (2.0 * pUp) / (M_AIR * R_GAS * (tUp > 200 ? tUp : 200));
  const dnRaw = cdArea * Math.sqrt(invMRT * effDP) * dt;
  const invCap = (vA > 0 ? tA / vA : 0) + (vB > 0 ? tB / vB : 0);
  const dnEq = invCap > 0 ? adP / (R_GAS * invCap) : dnRaw;
  let dn = dnRaw;
  const eqLim = 0.42 * dnEq;
  if (dn > eqLim) dn = eqLim;
  const donorLim = 0.45 * nUp;
  if (dn > donorLim) dn = donorLim;
  return pos ? dn : -dn;
}

class Engine extends AudioWorkletProcessor {
  constructor(options) {
    super();
    this.rng = new FastRng(0x51a7b3cd);

    // Live control state (updated by port.onmessage or SharedArrayBuffer)
    this.T = { rpm: 900, load: 0, on: 1, miss: 0, exh: 0, cab: 0, gain: 1, ts: 1 };
    this.sabView = null;
    this.sabMap = DEFAULT_SAB_MAP;
    this.sabOffset = 0;

    // Smoothed state
    this.rpm = 900;
    this.load = 0;
    this.on = 0;
    this.cab = 0;
    this.ts = 1;
    this.sph = 0;
    this.pL = 0; this.pR = 0;
    this.cL = 0; this.cR = 0;

    // Crank master angle in [0, 720) degrees
    this.crankDeg = 0;
    this.thermoTick = 0;

    // Persistent convolution filters (so custom loaded WAV IR survives cfg tweaks)
    this.convL = new ConvolutionFilter(256);
    this.convR = new ConvolutionFilter(256);
    this.hasCustomIR = false;
    this.leveler = new LevelingFilter();

    // Optional SharedArrayBuffer passed directly in AudioWorkletNode processorOptions
    const po = options && options.processorOptions;
    if (po && po.sab) this.attachSAB(po.sab, po.sabMap, po.sabOffset);

    this.configure(po && po.cfg ? po.cfg : {});

    this.port.onmessage = e => {
      const d = e.data;
      if (!d) return;
      if (d.tq && d.tq.length) {
        TQ.length = 0;
        for (let i = 0; i < d.tq.length; i++) TQ.push(d.tq[i]);
      }
      if (d.sab) this.attachSAB(d.sab, d.sabMap, d.sabOffset);
      if (d.ir) {
        this.convL.loadIR(d.ir);
        this.convR.loadIR(d.ir);
        this.hasCustomIR = true;
      }
      if (d.preset && !d.cfg) {
        this.configure({ preset: d.preset });
      } else if (d.cfg) {
        this.configure(d.cfg);
      }
      for (const k of ['rpm', 'load', 'on', 'miss', 'exh', 'cab', 'gain', 'ts']) {
        if (k in d) this.T[k] = d[k];
      }
    };
  }

  attachSAB(sab, map, offset = 0) {
    if (sab instanceof SharedArrayBuffer || (typeof ArrayBuffer !== 'undefined' && sab instanceof ArrayBuffer)) {
      this.sabView = new Float32Array(sab);
      this.sabOffset = offset | 0;
      this.sabMap = map ? { ...DEFAULT_SAB_MAP, ...map } : DEFAULT_SAB_MAP;
    }
  }

  readSAB() {
    const v = this.sabView;
    if (!v) return;
    const o = this.sabOffset, m = this.sabMap, T = this.T;
    if (m.rpm >= 0 && o + m.rpm < v.length) { const x = v[o + m.rpm]; if (Number.isFinite(x)) T.rpm = x; }
    if (m.load >= 0 && o + m.load < v.length) { const x = v[o + m.load]; if (Number.isFinite(x)) T.load = clamp(x, 0, 1); }
    if (m.on >= 0 && o + m.on < v.length) { const x = v[o + m.on]; if (Number.isFinite(x)) T.on = clamp(x, 0, 1); }
    if (m.miss >= 0 && o + m.miss < v.length) { const x = v[o + m.miss]; if (Number.isFinite(x)) T.miss = clamp(x, 0, 1); }
    if (m.exh >= 0 && o + m.exh < v.length) { const x = v[o + m.exh]; if (Number.isFinite(x)) T.exh = clamp(x, 0, 1); }
    if (m.cab >= 0 && o + m.cab < v.length) { const x = v[o + m.cab]; if (Number.isFinite(x)) T.cab = clamp(x, 0, 1); }
    if (m.gain >= 0 && o + m.gain < v.length) { const x = v[o + m.gain]; if (Number.isFinite(x)) T.gain = Math.max(0, x); }
    if (m.ts >= 0 && o + m.ts < v.length) { const x = v[o + m.ts]; if (Number.isFinite(x) && x > 0) T.ts = clamp(x, 0.05, 1); }
  }

  configure(userCfg) {
    const presetObj = (userCfg && userCfg.preset && PRESETS[userCfg.preset]) ? PRESETS[userCfg.preset] : null;
    const base = presetObj ? merge(DEF, presetObj) : DEF;
    const C = this.C = merge(base, userCfg || {});

    const n = Math.max(1, Math.min(16, C.cylinders | 0));
    this.nCyl = n;
    C.redline = Math.max(1500, C.redline || 5600);
    C.pipes = (C.pipes && C.pipes.length ? C.pipes : DEF.pipes).map(p => ({ len: 2.0, loss: 0.28, fb: 0.8, ...p }));
    C.bankOf = C.bankOf || [];
    this.nb = Math.max(1, C.pipes.length);

    // Firing order & crank phase offsets (0..720 deg)
    const order = (C.firingOrder && C.firingOrder.length === n)
      ? C.firingOrder
      : Array.from({ length: n }, (_, i) => i + 1);
    const fa = (C.fireAngles && C.fireAngles.length === n)
      ? C.fireAngles
      : Array.from({ length: n }, (_, i) => i * 720 / n);

    // Map each cylinder index (0..n-1) to its firing angle so cyl reaches TDC-firing (360 deg) at master=fa[k]
    this.cylOffsetDeg = new Float32Array(n);
    this.cylBank = new Int32Array(n);
    for (let k = 0; k < n; k++) {
      const cylIdx = clamp((order[k] | 0) - 1, 0, n - 1);
      const ang = ((fa[k] % 720) + 720) % 720;
      this.cylOffsetDeg[cylIdx] = (360 - ang + 720) % 720;
    }
    for (let i = 0; i < n; i++) {
      this.cylBank[i] = ((C.bankOf[i] | 0) % this.nb + this.nb) % this.nb;
    }

    // Physical cylinder geometry (auto-scaled if dispScale changed without explicit bore/stroke)
    const scaleL = (userCfg && (userCfg.bore || userCfg.stroke)) ? 1.0 : Math.cbrt(Math.max(0.25, C.dispScale || 1.0));
    const bore = (C.bore || 0.1016) * scaleL;
    const stroke = (C.stroke || 0.0884) * scaleL;
    const rodLen = (C.rodLength || stroke * 1.65) * scaleL;
    const cr = clamp(C.compressionRatio || 9.5, 6.0, 15.0);

    const geom = buildVolumeLUT(bore, stroke, rodLen, cr);
    this.volLUT = geom.lut;
    this.cylVd = geom.vd;
    this.totalDisp = geom.vd * n;

    // Valve curtain constants (Cd * pi * D_valve)
    const dIn = (userCfg && userCfg.intakeValveDia) ? C.intakeValveDia : bore * 0.47;
    const dEx = (userCfg && userCfg.exhaustValveDia) ? C.exhaustValveDia : bore * 0.38;
    this.inValveK = 0.66 * Math.PI * dIn * (C.intake.runnerFlow || 1.0);
    this.exValveK = 0.64 * Math.PI * dEx;

    // Camshaft lift tables
    const cam = C.cam;
    this.inCamLUT = buildCamLUT(cam.intakeCenterDeg, cam.intakeDurationDeg, cam.intakeLift, cam.ramp);
    this.exCamLUT = buildCamLUT(cam.exhaustCenterDeg, cam.exhaustDurationDeg, cam.exhaustLift, cam.ramp);

    // Scale intake plenum & throttle body automatically to total displacement & redline
    const dispRatio = this.totalDisp / 0.00573; // relative to 5.73L reference V8
    const rpmRatio = C.redline / 5600;
    this.plenumV = Math.max(0.0006, this.totalDisp * (C.intake.plenumScale || 0.85));
    this.plenumN = (P_ATM * 0.55 * this.plenumV) / (R_GAS * 308);
    this.plenumT = 308.0;
    this.prevPlenumP = P_ATM * 0.55;
    this.thrMaxArea = 0.0024 * dispRatio * Math.pow(rpmRatio, 0.75);
    this.thrIdleArea = 0.000058 * dispRatio;

    // Normalization reference for molar flow -> audio amplitude
    this.flowNorm = 1.0 / Math.max(0.5, this.cylVd * 13500.0);

    // Cylinder thermodynamic states (pre-allocated typed arrays -> zero GC in process())
    this.cylN = new Float32Array(n);
    this.cylT = new Float32Array(n);
    this.cylV = new Float32Array(n);
    this.cylFuel = new Float32Array(n);
    this.cylBurn = new Uint8Array(n);
    this.cylPrevInLift = new Float32Array(n);
    this.cylPrevExLift = new Float32Array(n);
    this.cylVar = new Float32Array(n);

    // Primary exhaust runner delay lines (per cylinder -> bank collector)
    this.primPipe = new Array(n);
    const primLens = C.primaryLengths;
    for (let i = 0; i < n; i++) {
      const phi = (this.crankDeg + this.cylOffsetDeg[i]) % 720;
      const v0 = sampleLUT720(this.volLUT, phi);
      this.cylV[i] = v0;
      this.cylT[i] = 360.0;
      this.cylN[i] = (P_ATM * v0) / (R_GAS * 360.0);
      this.cylFuel[i] = this.cylN[i] * 0.6;
      this.cylBurn[i] = 0;
      this.cylVar[i] = 1.0 - C.idleLope * 0.45 + this.rng.next() * C.idleLope * 0.9;

      // Default slightly staggered primary lengths along bank for realistic header harmonics
      const defaultLen = 0.48 + (i % Math.max(1, Math.ceil(n / this.nb))) * 0.055;
      const len = (primLens && primLens[i] > 0.1) ? primLens[i] : defaultLen;
      this.primPipe[i] = new DelayLine(len, C_EXHAUST);
    }

    // Per-bank exhaust collector plenums, waveguides, DC blockers, derivative state
    const nb = this.nb;
    this.exV = new Float32Array(nb);
    this.exN = new Float32Array(nb);
    this.exT = new Float32Array(nb);
    this.exFuel = new Float32Array(nb);
    this.exExitArea = new Float32Array(nb);
    this.bankFlow = new Float32Array(nb);
    this.prevBankFlow = new Float32Array(nb);
    this.dcX = new Float32Array(nb);
    this.dcY = new Float32Array(nb);
    this.prevAc = new Float32Array(nb);
    this.pipeOut = new Float32Array(nb);
    this.pipes = new Array(nb);

    const bankDisp = this.totalDisp / nb;
    for (let b = 0; b < nb; b++) {
      this.exV[b] = Math.max(0.0005, bankDisp * 0.65);
      this.exT[b] = 620.0;
      this.exN[b] = (P_ATM * this.exV[b]) / (R_GAS * 620.0);
      this.exExitArea[b] = 0.0019 * (bankDisp / 0.00286) * Math.pow(rpmRatio, 0.6);
      this.pipes[b] = new FeedbackCombFilter(Math.max(0.25, C.pipes[b].len), C.pipes[b].fb);
    }

    // Audio DSP filters (stereo muffler/cabin chain + intake + valvetrain + block thump)
    const m = C.muffler;
    this.mfLpL = new Biquad('lp', m.lpHz, m.lpQ);
    this.mfLpR = new Biquad('lp', m.lpHz, m.lpQ);
    this.mfResL = new Biquad('bp', m.resHz, m.resQ);
    this.mfResR = new Biquad('bp', m.resHz, m.resQ);
    this.hpL = new Biquad('hp', C.hpHz, 0.707);
    this.hpR = new Biquad('hp', C.hpHz, 0.707);
    this.inBp = new Biquad('bp', C.intake.bpHz, C.intake.q);
    this.inLp = new Biquad('lp', clamp(C.intake.bpHz * 3.8, 900, 4500), 0.7);
    this.valHp = new Biquad('hp', C.valve.hpHz, 0.75);
    this.thumpLp = new Biquad('lp', C.thump.lpHz, 0.85);
    this.cabLpL = new Biquad('lp', C.cabin.lpHz, 0.65);
    this.cabLpR = new Biquad('lp', C.cabin.lpHz, 0.65);

    if (!this.hasCustomIR) {
      this.convL.buildProceduralIR(C.dsp.irTaps, C.dsp.irBright);
      this.convR.buildProceduralIR(C.dsp.irTaps, C.dsp.irBright);
    }
    this.leveler.set(C.dsp.levelTarget, C.dsp.levelFloor, C.dsp.levelAttack, C.dsp.levelRelease);

    // Transient accumulators between thermo sub-steps and audio rate
    this.intakeAcoustic = 0;
    this.valveImpact = 0;
    this.combThump = 0;
  }

  // One thermodynamic simulation step across intake plenum, all cylinders, and exhaust collectors
  stepThermo(dtSim) {
    const C = this.C, n = this.nCyl, nb = this.nb;
    const rpm = this.rpm, load = this.load, on = this.on, miss = this.T.miss, exhDmg = this.exhDmg;
    const rn = rpm / C.redline;
    const idleAmt = clamp((1450 - rpm) / 800, 0, 1);

    // Advance master crank angle (4-stroke cycle = 720 deg)
    const dDeg = rpm * 6.0 * dtSim; // (rpm / 60) * 360 * dtSim
    this.crankDeg += dDeg;
    if (this.crankDeg >= 720.0) this.crankDeg -= 720.0;

    // 1. Atmosphere <-> Intake Plenum flow across throttle butterfly
    const pPlenum = (this.plenumN * R_GAS * this.plenumT) / this.plenumV;
    // Slight breathing shaping from WebNG torque table
    const veScale = 0.72 + 0.38 * sampleTorque(rpm);
    const thrOpen = Math.pow(clamp(load, 0, 1), 1.55);
    const thrArea = (this.thrIdleArea + (this.thrMaxArea - this.thrIdleArea) * thrOpen) * veScale;
    const dnThr = orificeFlow(P_ATM, T_ATM, 0, 1e9, pPlenum, this.plenumT, this.plenumV, this.plenumN, thrArea, dtSim);

    if (dnThr > 0) {
      const nNew = this.plenumN + dnThr;
      this.plenumT = (this.plenumN * this.plenumT + dnThr * T_ATM) / nNew;
      this.plenumN = nNew;
    } else if (dnThr < 0) {
      this.plenumN = Math.max(1e-6, this.plenumN + dnThr);
    }
    this.plenumT += (308.0 - this.plenumT) * (dtSim * 8.0);

    // Spark advance & combustion window
    const ign = C.ignition;
    const advDeg = ign.idleAdvanceDeg + (ign.maxAdvanceDeg - ign.idleAdvanceDeg) * clamp(rn * 1.15 - load * 0.2, 0, 1);
    const sparkStart = 360.0 - advDeg;
    const burnDur = ign.burnDurationDeg;
    const sparkEnd = sparkStart + burnDur;

    // Overrun decel fuel cut vs slight rich pop mixture
    const overrun = (load < 0.055 && rpm > 1650);
    const fuelMixRatio = on < 0.2 ? 0.0 : (overrun ? 0.28 : 1.0);

    // Reset per-step accumulators
    for (let b = 0; b < nb; b++) {
      this.prevBankFlow[b] = this.bankFlow[b];
      this.bankFlow[b] = 0;
    }
    let valveImpSum = 0;
    let thumpSum = 0;

    const pExhArr = this.exN; // scratch reuse avoided; compute inline per bank
    const volLUT = this.volLUT, inCam = this.inCamLUT, exCam = this.exCamLUT;
    const inK = this.inValveK, exK = this.exValveK;
    const flowNorm = this.flowNorm;
    const invDt = 1.0 / dtSim;

    // 2. Per-cylinder piston kinematics, valve flow & combustion
    for (let i = 0; i < n; i++) {
      let phi = this.crankDeg + this.cylOffsetDeg[i];
      if (phi >= 720.0) phi -= 720.0;

      const b = this.cylBank[i];
      const vOld = this.cylV[i];
      const vNew = sampleLUT720(volLUT, phi);
      this.cylV[i] = vNew;

      let cN = this.cylN[i];
      let cT = this.cylT[i];
      let cFuel = this.cylFuel[i];

      // Adiabatic compression / expansion heating
      if (vNew !== vOld) {
        cT *= Math.pow(vOld / vNew, GAMMA - 1.0);
      }
      // Wall heat transfer keeps cylinder temps realistic
      cT += (430.0 - cT) * (dtSim * 16.0);
      cT = clamp(cT, 220.0, 3400.0);

      let cP = (cN * R_GAS * cT) / vNew;

      // Camshaft valve lifts & seating impact
      const iLift = sampleLUT720(inCam, phi);
      const eLift = sampleLUT720(exCam, phi);
      const dILift = iLift - this.cylPrevInLift[i];
      const dELift = eLift - this.cylPrevExLift[i];
      if (this.cylPrevInLift[i] > 0 && iLift === 0) valveImpSum += Math.abs(dILift) * invDt;
      if (this.cylPrevExLift[i] > 0 && eLift === 0) valveImpSum += Math.abs(dELift) * invDt;
      this.cylPrevInLift[i] = iLift;
      this.cylPrevExLift[i] = eLift;

      // Intake valve flow (Plenum <-> Cylinder)
      if (iLift > 1e-6) {
        const curPlenumP = (this.plenumN * R_GAS * this.plenumT) / this.plenumV;
        const dnIn = orificeFlow(curPlenumP, this.plenumT, this.plenumV, this.plenumN, cP, cT, vNew, cN, inK * iLift, dtSim);
        if (dnIn > 0) {
          const nNext = cN + dnIn;
          cT = (cN * cT + dnIn * this.plenumT) / nNext;
          cN = nNext;
          cFuel += dnIn * fuelMixRatio;
          this.plenumN = Math.max(1e-6, this.plenumN - dnIn);
        } else if (dnIn < 0) {
          const out = -dnIn;
          const frac = cFuel / Math.max(1e-8, cN);
          cN = Math.max(1e-7, cN - out);
          cFuel = Math.max(0, cFuel - out * frac);
          const pNext = this.plenumN + out;
          this.plenumT = (this.plenumN * this.plenumT + out * cT) / pNext;
          this.plenumN = pNext;
        }
        cP = (cN * R_GAS * cT) / vNew;
      }

      // Ignition & Wiebe-style finite-duration combustion
      if (phi < 180.0) {
        this.cylBurn[i] = 0; // reset ignition latch on intake stroke
      } else if (phi >= sparkStart && phi < sparkEnd) {
        if (this.cylBurn[i] === 0) {
          // Trigger spark (unless engine off or damaged misfire)
          const misfire = (on < 0.25) || (miss > 0 && this.rng.next() < miss * 0.55);
          this.cylBurn[i] = misfire ? 2 : 1;
        }
        if (this.cylBurn[i] === 1 && cFuel > 1e-7) {
          const u = (phi - sparkStart) / burnDur; // 0..1 across burn window
          // Bell-shaped burn rate profile peaking near u ~ 0.45
          const burnFrac = clamp((dDeg / burnDur) * 2.6 * Math.sin(Math.PI * u), 0, 0.55);
          const dBurn = cFuel * burnFrac;
          cFuel -= dBurn;
          const jitter = this.cylVar[i] * (1.0 + this.rng.bi() * (0.04 + 0.16 * idleAmt));
          const dT = (dBurn * FUEL_ENERGY_MOL * jitter) / Math.max(1e-6, cN * CV_GAS);
          cT = clamp(cT + dT, 220.0, 3400.0);
          cP = (cN * R_GAS * cT) / vNew;
          thumpSum += dT * cN;
        }
      }

      // Exhaust valve flow (Cylinder <-> Exhaust Collector via Primary Runner)
      let exFlow = 0;
      if (eLift > 1e-6) {
        const exP = (this.exN[b] * R_GAS * this.exT[b]) / this.exV[b];
        const dnEx = orificeFlow(cP, cT, vNew, cN, exP, this.exT[b], this.exV[b], this.exN[b], exK * eLift, dtSim);
        if (dnEx > 0) {
          const frac = cFuel / Math.max(1e-8, cN);
          cN = Math.max(1e-7, cN - dnEx);
          const unburnedOut = dnEx * frac;
          cFuel = Math.max(0, cFuel - unburnedOut);
          this.exFuel[b] += unburnedOut;
          const eNext = this.exN[b] + dnEx;
          this.exT[b] = clamp((this.exN[b] * this.exT[b] + dnEx * cT) / eNext, 300.0, 2200.0);
          this.exN[b] = eNext;
          exFlow = dnEx * invDt * flowNorm;
        } else if (dnEx < 0) {
          const back = -dnEx;
          const nNext = cN + back;
          cT = clamp((cN * cT + back * this.exT[b]) / nNext, 220.0, 3400.0);
          cN = nNext;
          this.exN[b] = Math.max(1e-6, this.exN[b] - back);
          exFlow = dnEx * invDt * flowNorm;
        }
      }

      this.cylN[i] = cN;
      this.cylT[i] = cT;
      this.cylFuel[i] = cFuel;

      // Route exhaust pulse through this cylinder's primary header runner into bank collector
      const delayedPulse = this.primPipe[i].process(exFlow, 0.72);
      this.bankFlow[b] += delayedPulse;
    }

    // 3. Exhaust Collector plenums vent to atmosphere + physical overrun afterfire pops
    for (let b = 0; b < nb; b++) {
      const exP = (this.exN[b] * R_GAS * this.exT[b]) / this.exV[b];
      const exitA = this.exExitArea[b] * (1.0 + exhDmg * 0.9);
      const dnOut = orificeFlow(exP, this.exT[b], this.exV[b], this.exN[b], P_ATM, T_ATM, 0, 1e9, exitA, dtSim);
      this.exN[b] = Math.max(1e-6, this.exN[b] - dnOut);
      this.exT[b] += (560.0 - this.exT[b]) * (dtSim * 12.0);
      this.exFuel[b] *= Math.exp(-dtSim * 18.0);

      // Overrun exhaust burble & crackle when unburned fuel hits hot collector
      if (overrun && this.exFuel[b] > 1e-4 && this.rng.next() < dtSim * (14.0 + 18.0 * exhDmg)) {
        const pop = Math.min(this.exFuel[b], 0.002) * 1400.0 * (0.6 + this.rng.next());
        this.exFuel[b] *= 0.25;
        this.bankFlow[b] += pop;
        this.exT[b] = Math.min(1800.0, this.exT[b] + 180.0);
      }
    }

    // 4. Intake plenum pressure derivative & throttle airflow acoustic excitation
    const pPlenumNow = (this.plenumN * R_GAS * this.plenumT) / this.plenumV;
    const dpPlenum = (pPlenumNow - this.prevPlenumP) * 1.4e-5;
    this.prevPlenumP = pPlenumNow;
    const thrVel = Math.abs(dnThr * invDt) * flowNorm * 1.4;
    this.intakeAcoustic = (dpPlenum + thrVel * this.rng.bi() * (0.35 + 0.65 * load)) * (0.25 + 0.75 * load);

    // Smooth mechanical valve tick & combustion block thump impulses
    this.valveImpact = this.valveImpact * 0.84 + valveImpSum * 0.025;
    this.combThump = this.combThump * 0.88 + thumpSum * 0.12;
  }

  // One full internal audio sample -> this.cL, this.cR
  stepAudio() {
    const T = this.T, C = this.C, nb = this.nb;
    const rt = Math.max(T.rpm, 180);

    // Smooth control envelopes
    this.rpm += (rt - this.rpm) * 0.0022;
    this.load += (T.load - this.load) * 0.0035;
    this.on += (T.on - this.on) * 0.0008;
    this.cab += (T.cab - this.cab) * 0.0005;

    // Run thermodynamic solver at half rate (22 kHz) normally, or full rate (44.1 kHz) above 8500 RPM
    const highRpm = this.rpm > 8500;
    let interp = 1.0;
    if (highRpm) {
      this.stepThermo(1.0 / sampleRate);
    } else {
      if ((this.thermoTick & 1) === 0) {
        this.stepThermo(2.0 / sampleRate);
        interp = 0.5;
      } else {
        interp = 1.0;
      }
      this.thermoTick++;
    }

    const exhDmg = this.exhDmg;
    const nz = this.rng.bi();
    const derivMix = C.dsp.derivMix;
    const convMix = C.dsp.convMix;
    const po = this.pipeOut;

    // Exhaust bank waveguides (DC block -> DerivativeFilter -> FeedbackCombFilter)
    let sum = 0;
    for (let b = 0; b < nb; b++) {
      const raw = this.prevBankFlow[b] + (this.bankFlow[b] - this.prevBankFlow[b]) * interp;
      // 1-pole DC blocker (~22 Hz)
      const ac = raw - this.dcX[b] + 0.9968 * this.dcY[b];
      this.dcX[b] = raw;
      this.dcY[b] = ac;

      // DerivativeFilter: converts volume flow into acoustic pressure radiation
      const dAc = (ac - this.prevAc[b]) * 2.2;
      this.prevAc[b] = ac;
      const radiated = ac * (1.0 - derivMix) + dAc * derivMix;

      // Flow-modulated exhaust gas turbulence (zero hiss at silence)
      const turb = radiated * (1.0 + nz * (C.pulse.noise * 0.45 + 0.35 * exhDmg));
      const damp = clamp(C.pipes[b].loss + C.rasp * exhDmg, 0.04, 0.94);
      po[b] = this.pipes[b].process(turb, damp);
      sum += po[b];
    }

    // Bank-to-bank crossover (X-pipe / H-pipe)
    const xo = C.crossover;
    if (xo > 0 && nb > 1) {
      const mean = sum / nb;
      for (let b = 0; b < nb; b++) po[b] += (mean - po[b]) * xo;
    }

    // Build stereo bank pair before convolution & muffler
    let exL, exR;
    if (nb === 1) {
      exL = exR = po[0];
    } else {
      const mid = sum / nb;
      const diff = (po[0] - po[1]) * C.stereo;
      exL = mid + diff;
      exR = mid - diff;
    }

    // ConvolutionFilter (tailpipe/muffler IR)
    const convL = this.convL.process(exL);
    const convR = this.convR.process(exR);
    const wet = convMix * (1.0 - exhDmg * 0.55); // damaged exhaust sounds rawer/less muffled
    const cOutL = exL * (1.0 - wet) + convL * wet;
    const cOutR = exR * (1.0 - wet) + convR * wet;

    // Muffler low-pass + resonator + sub-rumble high-pass (exhaust damage partially bypasses muffler)
    const rg = C.muffler.resGain;
    const mufL = this.hpL.process(this.mfLpL.process(cOutL) + rg * this.mfResL.process(cOutL));
    const mufR = this.hpR.process(this.mfLpR.process(cOutR) + rg * this.mfResR.process(cOutR));
    const exhOutL = mufL * (1.0 - exhDmg * 0.45) + cOutL * (exhDmg * 0.65);
    const exhOutR = mufR * (1.0 - exhDmg * 0.45) + cOutR * (exhDmg * 0.65);

    // Intake induction, valvetrain mechanical tick, and combustion block thump
    const rn = this.rpm / C.redline;
    const inSig = this.inLp.process(this.inBp.process(this.intakeAcoustic)) * C.intake.gain * (0.45 + 1.15 * rn);
    const valSig = this.valHp.process(nz) * Math.min(0.35, this.valveImpact) * C.valve.gain * (0.3 + 0.7 * rn);
    const thumpSig = this.thumpLp.process(this.combThump) * C.thump.gain * 0.35;

    const extL = exhOutL * 1.15 + inSig + valSig;
    const extR = exhOutR * 1.15 + inSig + valSig;

    // LevelingFilter (AngeTheGreat automatic dynamic leveling before cabin/master)
    const peakMag = Math.max(Math.abs(extL), Math.abs(extR));
    const lvlGain = this.leveler.gainFor(peakMag);
    const levL = extL * lvlGain;
    const levR = extR * lvlGain;

    // Cabin interior blend
    const cab = this.cab;
    const cabBody = C.cabin.body;
    const cabThump = thumpSig * C.cabin.thump * lvlGain;
    const mixL = levL + (this.cabLpL.process(levL) * cabBody + cabThump - levL) * cab;
    const mixR = levR + (this.cabLpR.process(levR) * cabBody + cabThump - levR) * cab;

    // Master gain, ignition gate, slow-motion saturation
    const g = this.on * this.gx;
    const drive = 1.0 + (1.0 - this.ts) * 0.85;
    this.cL = Math.tanh(mixL * g * drive);
    this.cR = Math.tanh(mixR * g * drive);
  }

  process(_, outs) {
    // Poll SharedArrayBuffer if attached
    if (this.sabView) this.readSAB();

    const o = outs[0];
    if (!o || !o.length) return true;
    const L = o[0], R = o[1] || o[0], n = L.length;
    const T = this.T, C = this.C;

    this.exhDmg = clamp(T.exh, 0, 1);
    this.gx = T.gain * (1.0 + C.rasp * this.exhDmg) * C.master * 1.55;
    const tts = clamp(T.ts, 0.05, 1.0);

    for (let i = 0; i < n; i++) {
      this.ts += (tts - this.ts) * 0.0004;
      this.sph += this.ts;
      while (this.sph >= 1.0) {
        this.sph -= 1.0;
        this.pL = this.cL;
        this.pR = this.cR;
        this.stepAudio();
      }
      L[i] = this.pL + (this.cL - this.pL) * this.sph;
      R[i] = this.pR + (this.cR - this.pR) * this.sph;
    }
    return true;
  }
}

registerProcessor('v8-engine', Engine);
