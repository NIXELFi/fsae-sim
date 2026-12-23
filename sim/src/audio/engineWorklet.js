// AudioWorklet host for the physically-modelled engine.
//
// The synthesiser must run on the audio thread. Rendering it on the main
// thread and pushing buffers would put every garbage collection, layout and
// WebGL draw between the engine and the speaker, and the result is a note that
// crackles whenever the frame time moves -- which, in a driving game, is
// exactly when the engine is doing something interesting.
//
// The processor owns the model. The main thread only ever posts an operating
// point: rpm, throttle, torque. That is a deliberately narrow interface, and it
// is the same one the Rust build uses.

import {
  EngineAudio,
  cbr600rrSdm26,
  singleCylinder450,
  DEFAULT_AUDIO_CONFIG,
} from "./engineAudio.js";
import { RecordedEngine, parseBank } from "./recordedEngine.js";

/**
 * The recording against the physical model. `gain` puts the two at the same
 * loudness at full load; `under` is how much of the model stays beneath it:
 * more on a closed throttle and in a cut, where the pops and the cut cylinders
 * are the model's, and more in the cockpit, where the intake is.
 */
export const RECORDED = { gain: 0.33, under: 0.10, underClosed: 0.8, cockpit: 0.10 };

/** Gear change: level while the ignition is cut, and the bark after it. */
export const SHIFT = { dip: 0.22, bark: 1.6, barkBlocks: 22 };

const ENGINES = {
  "cbr600rr-sdm26": cbr600rrSdm26,
  "single-450": singleCylinder450,
};

class EngineProcessor extends AudioWorkletProcessor {
  constructor(options) {
    super();
    const opts = (options && options.processorOptions) || {};
    const make = ENGINES[opts.engine] || cbr600rrSdm26;

    this.engine = new EngineAudio(make(), {
      ...DEFAULT_AUDIO_CONFIG,
      // `sampleRate` is a global inside an AudioWorkletGlobalScope. Using the
      // context's actual rate matters: the delay lines are sized in samples, so
      // a model built for 48 kHz running in a 44.1 kHz context would put every
      // pipe resonance about 9% sharp.
      sampleRate,
      ...(opts.config || {}),
    });

    // A bank that will not parse costs the recording, not the engine.
    let bank = null;
    try { bank = opts.bank ? parseBank(opts.bank) : null; } catch { /* the model plays alone */ }
    this.recorded = bank ? new RecordedEngine(bank, sampleRate) : null;
    this.under = RECORDED.underClosed;
    this.silent = false;
    this.gain = 1;
    // The rates below are per block at 48 kHz; this keeps their timing on a
    // device running at another rate.
    this.blocks = 48000 / sampleRate;
    this.applied = 0;
    this.shiftGain = 1; this.bark = 0; this.heldThrottle = 0; this.heldLevel = 0;

    this.port.onmessage = (e) => {
      const m = e.data || {};
      switch (m.type) {
        case "operating-point":
          this.shift = !!m.shift;
          this.engine.setOperatingPoint(m.rpm, m.throttle, m.torqueNm, !!m.cut, !!m.overrun);
          break;
        case "running":
          this.engine.setRunning(!!m.running);
          break;
        case "parameters":
          this.engine.setParameters(m.parameters || {});
          break;
        case "cabin":
          this.engine.setCabin(m.cabin);
          break;
        case "gain":
          this.gain = Math.min(Math.max(m.gain, 0), 2);
          break;
        case "reset":
          this.engine.reset();
          break;
        case "timeline":
          // Offline rendering (a replay exported to video): every operating
          // point up front, each applied once the render clock reaches its
          // `at`. Live messages would race the renderer, which runs as fast
          // as it can.
          this.timeline = m.points || [];
          this.timelineAt = 0;
          this.port.postMessage({ type: "timeline-ready" });
          break;
        default:
          break;
      }
    };
  }

  process(_inputs, outputs) {
    const out = outputs[0];
    if (!out || out.length === 0) return true;

    const channel = out[0];
    const tl = this.timeline;
    if (tl) {
      // `currentTime` is the start of this render quantum (128 samples).
      while (this.timelineAt < tl.length && tl[this.timelineAt].at <= currentTime) {
        const m = tl[this.timelineAt++];
        this.shift = !!m.shift;
        this.engine.setOperatingPoint(m.rpm, m.throttle, m.torqueNm, !!m.cut, !!m.overrun);
      }
    }
    const crank = this.engine.crankDeg, level = this.engine.level;
    this.engine.render(channel);
    if (this.recorded) {
      const op = this.engine.op, open = op.cut ? 0.4 : Math.min(1, op.throttle * 2);
      const to = RECORDED.underClosed + (RECORDED.under - RECORDED.underClosed) * open + (this.engine.config.cabin === "cockpit" ? RECORDED.cockpit : 0);
      const rate = (a) => 1 - (1 - a) ** this.blocks;
      if (!this.shift) this.under += (to - this.under) * rate(0.12);
      // A shift: the real car drops about 12 dB and barks as it catches, it
      // does not fall silent. So the recording keeps the load it had and is
      // only turned down, then overshoots for a moment on re-engagement.
      let rop = op, l0 = level, l1 = this.engine.level, g0 = this.shiftGain;
      if (this.shift) {
        rop = { rpm: op.rpm, throttle: this.heldThrottle, cut: false };
        l0 = l1 = this.heldLevel; this.shiftGain += (SHIFT.dip - this.shiftGain) * rate(0.14); this.bark = SHIFT.barkBlocks / this.blocks;
        const under = RECORDED.under + (this.engine.config.cabin === "cockpit" ? RECORDED.cockpit : 0);
        this.under += (under - this.under) * rate(0.3);
      } else {
        this.heldThrottle = op.throttle; this.heldLevel = this.engine.level;
        const barking = this.bark > 0 && op.throttle > 0.3;
        this.shiftGain += ((barking ? SHIFT.bark : 1) - this.shiftGain) * rate(0.25);
        if (this.bark > 0) this.bark--;
      }
      // Coming back on, the model's own level is still down from the cut. Go
      // there from where the recording is, not in one step.
      let from = l0 * g0, target = l1 * this.shiftGain;
      if (!this.shift && this.bark > 0) { from = this.applied; target = from + (target - from) * rate(0.25); }
      this.applied = target;
      this.recorded.mix(channel, rop, crank, from, target, this.under, RECORDED.gain);
    }

    if (this.gain !== 1) {
      for (let i = 0; i < channel.length; i++) channel[i] *= this.gain;
    }
    // Mono model, so copy rather than render twice.
    for (let c = 1; c < out.length; c++) out[c].set(channel);

    // Never return false: that permanently ends the processor, and there is no
    // way to restart it short of rebuilding the whole node.
    return true;
  }
}

registerProcessor("engine-processor", EngineProcessor);
