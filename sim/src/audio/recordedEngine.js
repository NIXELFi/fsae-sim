// The real engine, played back crank-synchronously.
//
// data/engine-cycles.bin holds ~900 consecutive 720-degree cycles of the SDM26
// engine, cut from a phone video of one slow rev from fast idle to the limiter
// (tools/audio/build_bank.py). Each is resampled to a fixed number of samples
// per cycle, so all of them line up on cam angle and any one can follow any
// other. The player lays down short runs of consecutive cycles recorded at the
// rpm the sim is at, each overlapping the next by one cycle, driven by the
// physical model's own crank: the pitch is exact, the timbre is the engine's.
//
// The recording is an engine revving freely, so load is not in it. What load
// does -- level, the closed-throttle dulling, the ignition cut, the pops -- comes
// from the operating point here and from the physical model mixed underneath.

import { Rng } from "./engineAudio.js";

const RUN = 6;                 // cycles in a run, the last one a crossfade
const REACH = 5;               // cycles either side of the sim's rpm a run may start

/** @param {ArrayBuffer} buf  @returns {object|null} */
export function parseBank(buf) {
  const v = new DataView(buf);
  if (buf.byteLength < 20 || v.getUint32(0, false) !== 0x454e4743 || v.getUint32(4, true) !== 1) return null;
  const n = v.getUint32(8, true), len = v.getUint32(12, true), idle = v.getUint32(16, true);
  if (buf.byteLength < 20 + n * 4 + n * len * 2) return null;
  return { n, len, idle, rpm: new Float32Array(buf, 20, n), pcm: new Int16Array(buf, 20 + n * 4, n * len) };
}

export class RecordedEngine {
  constructor(bank, sampleRate) {
    this.bank = bank;
    this.fs = sampleRate;
    this.rng = new Rng(0x51de);
    // The sweep's rpm rises but for cycle-to-cycle scatter: a running maximum
    // makes it searchable.
    this.up = Float32Array.from(bank.rpm.subarray(bank.idle));
    for (let i = 1; i < this.up.length; i++) this.up[i] = Math.max(this.up[i], this.up[i - 1]);
    this.idleRpm = bank.rpm.subarray(0, bank.idle).reduce((a, b) => a + b, 0) / Math.max(1, bank.idle);
    this.cur = 0; this.next = 0; this.k = 0; this.last = 0; this.half = 0;
    this.gate = 1; this.gateTo = 1; this.lp1 = 0; this.lp2 = 0; this.bright = 1;
    this.next = this.pick(this.idleRpm);
  }

  find(rpm) {
    let a = 0, b = this.up.length - 1;
    while (a < b) { const m = (a + b) >> 1; if (this.up[m] < rpm) a = m + 1; else b = m; }
    return a;
  }

  /** First cycle of a run recorded near `rpm`, and not the one just played. */
  pick(rpm) {
    const { n, idle } = this.bank, u = () => this.rng.uniform() * 0.5 + 0.5, low = this.up[0];
    // Between the idle clip and the bottom of the sweep nothing was recorded:
    // change over once, midway, rather than flutter between the two.
    const split = 0.5 * (this.idleRpm + low);
    this.idling = idle > RUN + 1 && rpm < split + (this.idling ? 150 : -150);
    if (this.idling) return 1 + Math.floor(u() * (idle - RUN - 1));
    // Of the runs near this rpm, one whose lead-in looks most like the cycle it
    // will fade out of: a splice between unlike cycles smears the harmonics.
    // Held off the ends, so there is always somewhere else to go.
    const top = n - RUN - 1, mid = Math.max(idle + 1 + REACH, Math.min(top - REACH, idle + this.find(rpm) - (RUN >> 1))), out = this.cur + RUN - 2;
    let c = mid, best = -Infinity;
    for (let d = -REACH; d <= REACH; d++) {
      const q = mid + d;
      if (Math.abs(q - this.cur) < 2) continue;
      const score = this.alike(q - 1, out) + 0.12 * u();
      if (score > best) { best = score; c = q; }
    }
    return c;
  }

  /** Correlation of two cycles, from every sixth sample. */
  alike(p, q) {
    const { len, pcm } = this.bank;
    let xy = 0, xx = 1, yy = 1;
    for (let i = 0, a = p * len, b = q * len; i < len; i += 6) { const x = pcm[a + i], y = pcm[b + i]; xy += x * y; xx += x * x; yy += y * y; }
    return xy / Math.sqrt(xx * yy);
  }

  at(cycle, frac) {
    const { len, pcm } = this.bank, x = frac * len, i = Math.floor(x), t = x - i;
    const p = cycle * len + i, m = pcm.length - 1;
    const y0 = pcm[p > 0 ? p - 1 : 0], y1 = pcm[p], y2 = pcm[p < m ? p + 1 : m], y3 = pcm[p + 1 < m ? p + 2 : m];
    return (y1 + 0.5 * t * (y2 - y0 + t * (2 * y0 - 5 * y1 + 4 * y2 - y3 + t * (3 * (y1 - y2) + y3 - y0)))) / 32768;
  }

  /**
   * Add into `out`, already holding the physical model's block.
   * @param op    the model's operating point (rpm, throttle, cut, overrun)
   * @param crank crank angle at the first sample, degrees of 720
   * @param level output level at the first and last sample
   * @param model how much of the physical model to keep under it
   * @param gain  the recording's own level
   */
  mix(out, op, crank, level0, level1, model, gain) {
    if (!Number.isFinite(op.rpm + op.throttle + crank + level0 + level1)) return;
    const step = (op.rpm * 6) / this.fs / 720;
    let f = crank / 720;
    const load = Math.min(1, op.throttle * 1.25), n = out.length;
    // A closed throttle takes the top off: there is no blowdown to speak of.
    const fc = 900 + 11000 * load * load, a = 1 - Math.exp((-2 * Math.PI * fc) / this.fs);
    const slew = 1 - Math.exp(-1 / (0.0012 * this.fs)), glide = 1 - Math.exp(-1 / (0.02 * this.fs));
    for (let s = 0; s < n; s++) {
      if (f >= 1) f -= 1;
      if (f < this.last) {                       // a new cycle
        if (++this.k >= RUN - 1) { this.k = 0; this.cur = this.next; this.next = this.pick(op.rpm); }
      }
      this.last = f;
      // Per firing, as the ECU cuts it: some fire, some do not.
      const half = Math.floor(f * 4);
      if (half !== this.half) { this.half = half; this.gateTo = op.cut && this.rng.uniform() > 0 ? 0.10 : 1; }
      this.gate += (this.gateTo - this.gate) * slew;
      let y = this.at(this.cur + this.k, f);
      if (this.k === RUN - 2) {
        // The last cycle of a run is the first of the next one, faded in. Its
        // successor starts one cycle on.
        const w = 0.5 - 0.5 * Math.cos(Math.PI * f);
        y = y * (1 - w) + this.at(this.next - 1 < 0 ? 0 : this.next - 1, f) * w;
      }
      this.bright += (a - this.bright) * glide;
      this.lp1 += (y - this.lp1) * this.bright; this.lp2 += (this.lp1 - this.lp2) * this.bright;
      const lv = level0 + (level1 - level0) * (s / n);
      const v = out[s] * model + this.lp2 * this.gate * lv * gain;
      out[s] = v > 1 ? 1 : v < -1 ? -1 : v;
      f += step;
    }
  }
}
