// The real engine's sound, resynthesised: one clean cycle per 500 rpm measured
// from recordings of SDM26 driving, under load and outdoors, with the noise
// those averages leave behind put back at the crank angles it came from. It
// plays over the physical model (engineAudio.js) at the model's crank angle,
// so pitch, cuts and shifts are the sim's own. The bank is
// data/engine-cycles.bin, built by tools/audio/build_tables.py.
import { Rng } from "./engineAudio.js";

/**
 * How the resynthesis is voiced, against recordings of the car driving.
 *   top     dB off everything above about 5 kHz
 *   body    dB on everything below about 700 Hz
 *   crack   0..1, how far the upper band opens and shuts with each firing
 *   uneven  how much one firing differs from the next
 *   cyl     each cylinder's own strength, in firing order
 *   wander  dB of slow unsteadiness, as load and wind move it about
 *   noise   gain on the noise between the harmonics
 */
export const VOICE = { top: 6, body: 1.25, crack: 0.38, uneven: 0.28, cyl: [1.035, 0.97, 1.02, 0.975], wander: 0.65, noise: 1 };

/** @param {ArrayBuffer} buf  @returns {object|null} */
export function parseBank(buf) {
  const v = new DataView(buf);
  if (buf.byteLength < 20 || v.getUint32(0, false) !== 0x454e4733 || v.getUint32(4, true) !== 1) return null;
  const n = v.getUint32(8, true), len = v.getUint32(12, true), m = v.getUint32(16, true);
  if (buf.byteLength < 20 + n * 4 * (1 + len + m)) return null;
  return {
    n, len, m, rpm: new Float32Array(buf, 20, n), tab: new Float32Array(buf, 20 + n * 4, n * len),
    env: new Float32Array(buf, 20 + n * 4 * (1 + len), n * m),
  };
}

export class RecordedEngine {
  constructor(bank, sampleRate) {
    this.bank = bank;
    this.fs = sampleRate;
    this.rng = new Rng(0x51de);
    this.half = -1; this.gate = 1; this.gateTo = 1; this.lp1 = 0; this.lp2 = 0; this.bright = 1;
    this.jit = 1; this.jitTo = 1; this.n1 = 0; this.n2 = 0;
    this.t1 = 0; this.t2 = 0; this.b1 = 0; this.c1 = 0; this.w1 = 0; this.w2 = 0;
    // Where in the firing each table's upper band peaks, so `crack` opens there.
    this.peak = Array.from({ length: bank.n }, (_, k) => {
      let c = 0, q = 0;
      for (let i = 0; i < bank.len; i++) {
        const d = bank.tab[k * bank.len + ((i + 1) % bank.len)] - bank.tab[k * bank.len + i], a = (8 * Math.PI * (i + 0.5)) / bank.len;
        c += d * d * Math.cos(a); q += d * d * Math.sin(a);
      }
      return Math.atan2(q, c);
    });
    this.pos = -1;               // where between the tables, smoothed
    // Band the noise: 250 Hz to 3.5 kHz, and the gain that brings it to unit rms.
    this.aL = 1 - Math.exp((-2 * Math.PI * 3500) / sampleRate);
    this.aH = 1 - Math.exp((-2 * Math.PI * 250) / sampleRate);
    let a = 0, b = 0, sum = 0;
    for (let i = 0; i < 20000; i++) {
      a += (this.rng.uniform() - a) * this.aL; b += (a - b) * this.aH; sum += (a - b) * (a - b);
    }
    this.nGain = 1 / Math.sqrt(sum / 20000);
  }

  /** Add a block to `out`, which already holds the model's, at level `model`. */
  mix(out, op, crank, level0, level1, model, gain) {
    if (!Number.isFinite(op.rpm + op.throttle + crank + level0 + level1)) return;
    const { n, len, m, rpm, tab, env } = this.bank;
    const step = (op.rpm * 6) / this.fs / 720;
    let f = crank / 720;
    let j = 0;
    while (j < n - 2 && rpm[j + 1] < op.rpm) j++;
    const target = j + Math.max(0, Math.min(1, (op.rpm - rpm[j]) / (rpm[j + 1] - rpm[j])));
    if (this.pos < 0) this.pos = target;
    const load = Math.min(1, op.throttle * 1.25), count = out.length;
    const fc = 900 + 11000 * load * load, a = 1 - Math.exp((-2 * Math.PI * fc) / this.fs);
    const pole = (hz) => 1 - Math.exp((-2 * Math.PI * hz) / this.fs), pT = pole(6500), pB = pole(700), pC = pole(1500), pW = pole(14);
    const cutTop = 1 - 10 ** (-VOICE.top / 20), addBody = 10 ** (VOICE.body / 20) - 1;
    const slew = 1 - Math.exp(-1 / (0.0012 * this.fs)), glide = 1 - Math.exp(-1 / (0.02 * this.fs));
    for (let s = 0; s < count; s++) {
      if (f >= 1) f -= 1;
      const half = Math.floor(f * 4);
      if (half !== this.half) {
        this.half = half;
        this.gateTo = op.cut && this.rng.uniform() > 0 ? 0.10 : 1;
        // No two firings alike.
        this.jitTo = VOICE.cyl[half & 3] * (1 + VOICE.uneven * this.rng.uniform());
      }
      this.gate += (this.gateTo - this.gate) * slew;
      this.jit += (this.jitTo - this.jit) * slew;
      this.pos += (target - this.pos) * 0.002;
      const i0 = Math.min(n - 2, Math.floor(this.pos)), w = this.pos - i0;
      const x = f * len, i = Math.floor(x), t = x - i, i1 = (i + 1) % len;
      const p = i0 * len, q = p + len;
      const lo = tab[p + i] + (tab[p + i1] - tab[p + i]) * t;
      const hi = tab[q + i] + (tab[q + i1] - tab[q + i]) * t;
      const e = f * m, k = Math.floor(e), u = e - k, k1 = (k + 1) % m, r = i0 * m;
      const el = env[r + k] + (env[r + k1] - env[r + k]) * u;
      const eh = env[r + m + k] + (env[r + m + k1] - env[r + m + k]) * u;
      this.n1 += (this.rng.uniform() - this.n1) * this.aL; this.n2 += (this.n1 - this.n2) * this.aH;
      let y = (lo + (hi - lo) * w) * this.jit + (el + (eh - el) * w) * (this.n1 - this.n2) * this.nGain * VOICE.noise;
      this.b1 += (y - this.b1) * pB; this.t1 += (y - this.t1) * pT; this.t2 += (this.t1 - this.t2) * pT;
      y += addBody * this.b1 - cutTop * (y - this.t2);
      if (VOICE.crack) {
        this.c1 += (y - this.c1) * pC;
        const ph = this.peak[w < 0.5 ? i0 : i0 + 1];
        y = this.c1 + (y - this.c1) * Math.sqrt(1 + VOICE.crack * load * Math.cos(8 * Math.PI * f - ph));
      }
      // Two poles at 14 Hz bring uniform noise down to about 0.02 of itself.
      this.w1 += (this.rng.uniform() - this.w1) * pW; this.w2 += (this.w1 - this.w2) * pW;
      y *= Math.exp(0.1151 * VOICE.wander * Math.max(-2.5, Math.min(2.5, this.w2 * 58)));
      this.bright += (a - this.bright) * glide;
      this.lp1 += (y - this.lp1) * this.bright; this.lp2 += (this.lp1 - this.lp2) * this.bright;
      const lv = level0 + (level1 - level0) * (s / count);
      const v = out[s] * model + this.lp2 * this.gate * lv * gain;
      out[s] = v > 1 ? 1 : v < -1 ? -1 : v;
      f += step;
    }
  }
}
