// The recorded engine (src/audio/recordedEngine.js) stays in its bank, stays
// finite and keeps the sim's pitch, across everything the sim can ask of it.
import { readFileSync } from "node:fs";
import { RecordedEngine, parseBank } from "../src/audio/recordedEngine.js";

let fails = 0;
const ok = (c, m) => { console.log(`  ${c ? "ok  " : "FAIL"}  ${m}`); if (!c) fails++; };
const raw = readFileSync(new URL("../data/engine-cycles.bin", import.meta.url));
const buf = raw.buffer.slice(raw.byteOffset, raw.byteOffset + raw.byteLength);
const bank = parseBank(buf);
ok(bank && bank.n >= 15 && bank.len === 1024 && bank.rpm.every((r, i) => !i || r > bank.rpm[i - 1]) && bank.rpm[bank.n - 1] >= 13000, `bank parses: ${bank?.n} tables, rising, up to ${bank?.rpm[bank.n - 1]} rpm`);
ok(parseBank(new ArrayBuffer(8)) === null && parseBank(buf.slice(0, 5000)) === null, "a short or cut-off file is refused");

const FS = 48000;
/** Run it over rpm(t); returns the samples. */
function drive(secs, rpmAt, op = () => ({})) {
  const e = new RecordedEngine(bank, FS), out = new Float32Array(Math.floor((secs * FS) / 128) * 128);
  let crank = 0;
  for (let i = 0; i < out.length; i += 128) {
    const t = i / FS, rpm = rpmAt(t), ch = out.subarray(i, i + 128);
    e.mix(ch, { rpm, throttle: 1, cut: false, overrun: false, ...op(t) }, crank, 1, 1, 0, 0.33);
    crank = (crank + (rpm * 6 * 128) / FS) % 720;
  }
  return out;
}
const rms = (x) => Math.sqrt(x.reduce((a, v) => a + v * v, 0) / x.length);
const step = (x) => { let m = 0; for (let i = 1; i < x.length; i++) m = Math.max(m, Math.abs(x[i] - x[i - 1])); return m; };
/** Level of one frequency, Goertzel. */
const tone = (x, f) => { let a = 0, b = 0; for (let i = 0; i < x.length; i++) { a += x[i] * Math.cos((2 * Math.PI * f * i) / FS); b += x[i] * Math.sin((2 * Math.PI * f * i) / FS); } return Math.hypot(a, b) / x.length; };

for (const [name, secs, f, op] of [
  ["held on the limiter", 6, () => 14500, (t) => ({ cut: Math.sin(t * 40) > 0 })],
  ["past the top of the recording", 3, () => 16000],
  ["stopped and below idle", 3, (t) => t * 300],
  ["round the idle changeover", 6, (t) => 3700 + 400 * Math.sin(t * 9)],
  ["shifts and blips", 6, (t) => 8000 + 5500 * Math.sin(t * 13)],
  ["lifting", 4, () => 11000, (t) => ({ throttle: t % 1 > 0.5 ? 0 : 1 })],
]) {
  const x = drive(secs, f, op), tail = x.subarray(x.length - FS / 2);
  ok(x.every(Number.isFinite) && rms(tail) > 0.002 && step(x) < 0.12, `${name}: finite, still sounding (rms ${rms(tail).toFixed(3)}), no clicks (largest step ${step(x).toFixed(3)})`);
}
for (const rpm of [6000, 9000, 12000]) {
  const x = drive(2, () => rpm), f = rpm / 30, best = [0.97, 0.985, 1, 1.015, 1.03].map((k) => Math.max(tone(x, f * k), tone(x, 2 * f * k)));
  ok(best[2] === Math.max(...best), `${rpm} rpm sounds at its firing frequency, ${f} Hz`);
}
{ const e = new RecordedEngine(bank, FS), o = new Float32Array(128), op = { rpm: 9000, throttle: 1 };
  e.mix(o, { rpm: NaN, throttle: 1 }, 0, 1, 1, 0, 0.33); for (let i = 0; i < 20; i++) e.mix(o.fill(0), op, (i * 144) % 720, 1, 1, 0, 0.33);
  ok(o.every(Number.isFinite) && rms(o) > 0.001, "a bad operating point does not stick"); }
if (fails) { console.log(`${fails} FAILED`); process.exit(1); }
console.log("ALL CHECKS PASSED");
