// Graphics presets.
//
// The frame is fragment-bound: the cost goes with the number of pixels shaded
// and the textures each one reads, hardly at all with triangles (measured
// 2026-09-21, Intel UHD 770 vs Quadro P2000, 1080p). So nearly every lever
// here is a per-pixel one:
//
//   scale     render resolution against the window, and the cap on the
//             display's pixel ratio. The biggest lever by far: at 75% the
//             UHD 770 went from 60 to 96 fps on its own.
//   msaa      4x multisampling. A context attribute, so it only changes when
//             the page is next loaded; everything else here is live.
//   shadows   0 none (the contact darkening under the car stays), 1 two
//             cascades at 1024 with the hardware 2x2 compare only, 2 two
//             cascades at 2048 with four rotated taps on top.
//   detail    1 lays a second, coarser octave over the lot's asphalt and its
//             wear, so the tiles never show at range; 0 leaves it out.
//   sceneShadow  one static map of the shadows of buildings, trees and tents,
//             redrawn only when the car has moved 110 m; 0 for none.
//   cloudSize the baked cloud map (render/worldtex.js), made once, a tile a
//             frame, so a bigger one costs memory and not frame rate.
//   aniso     filtering on the ground tiles. Cheap on a real GPU, dear on a
//             weak one: Low goes without.
//
// Low also leaves the drifting cloud shade off the ground and the clouds out
// of every reflection but the paint's, and draws the generic lot in place of
// the real site.
//
// GPU ms a frame at 1080p on an Apple GPU, 2026-12-22, against the
// world as it was before the baked textures (both measured interleaved, so
// compare the pairs and not the absolute numbers with another machine's):
//
//                       High          Medium        Low      (before -> after)
//   autocross cockpit   2.80 -> 2.67  2.47 -> 2.01  1.53 -> 1.35
//   endurance chase     4.08 -> 4.31  2.55 -> 2.22  1.45 -> 1.30
//   MIS chase           4.30 -> 3.46  2.79 -> 1.84  1.77 -> 1.45
//
// Not yet measured on Intel integrated graphics with this world. The old
// one ran the cockpit at 60 / 101 / 171 fps on a UHD 770.

export const PRESETS = {
  // hdCar: the full-resolution team car (data/car-hd.glb) with carbon and
  // real metals, culled to what the driver can see from the seat.
  high:   { label: "High",   scale: 1.0,  maxDpr: 2, msaa: true,  shadows: 2, shadowSize: 2048, detail: 1, hdCar: true, sceneShadow: 2048, cloudSize: 2048, aniso: 8 },
  medium: { label: "Medium", scale: 1.0,  maxDpr: 1, msaa: false, shadows: 1, shadowSize: 1024, detail: 0, sceneShadow: 2048, cloudSize: 1024, aniso: 4 },
  low:    { label: "Low",    scale: 0.75, maxDpr: 1, msaa: false, shadows: 0, shadowSize: 1024, detail: 0, sceneShadow: 0, cloudSize: 512, aniso: 1 },
};
export const PRESET_ORDER = ["auto", "high", "medium", "low"];

const KEY = "fsae-sim.graphics";

/** The stored choice: "auto" or a preset id. */
export function loadGraphicsChoice() {
  try {
    const v = localStorage.getItem(KEY);
    return PRESET_ORDER.includes(v) ? v : "auto";
  } catch { return "auto"; }
}

export function saveGraphicsChoice(choice) {
  try { localStorage.setItem(KEY, choice); } catch { /* ignore */ }
}

/**
 * The GPU's name, from a throwaway context, so "auto" can pick a preset
 * BEFORE the real context is made (MSAA is fixed at creation). "" if the
 * browser hides it.
 */
export function probeGpuName() {
  try {
    const c = document.createElement("canvas");
    const gl = c.getContext("webgl2", { powerPreference: "high-performance" });
    if (!gl) return "";
    const ext = gl.getExtension("WEBGL_debug_renderer_info");
    const name = String(gl.getParameter(ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER) ?? "");
    gl.getExtension("WEBGL_lose_context")?.loseContext();
    return name;
  } catch { return ""; }
}

/**
 * The preset "auto" means on this GPU. Software rasterisers and basic
 * integrated graphics get Low; the better integrated parts (Iris Xe, Radeon
 * 680M/780M class, Apple silicon at its Retina ratio) get Medium; anything
 * discrete, or anything unrecognised, keeps High.
 */
export function autoPreset(gpuName) {
  const n = gpuName.toLowerCase();
  if (/swiftshader|llvmpipe|softpipe|basic render|microsoft basic/.test(n)) return "low";
  if (/intel/.test(n)) {
    if (/arc/.test(n) && !/arc(\(tm\))? (graphics\b|1\d\d[vt]\b)/.test(n)) return "high"; // discrete Arc A-series
    return /iris|arc/.test(n) ? "medium" : "low";                        // Iris Xe / Arc iGPU vs UHD, HD
  }
  // AMD integrated reports as a bare "Radeon(TM) Graphics" or a Vega nn.
  if (/amd|radeon/.test(n) && (/radeon\(tm\) graphics|radeon graphics|vega \d|radeon(\(tm\))? \d{3}m\b/.test(n))) return "medium";
  if (/apple m\d/.test(n)) return "medium";
  return "high";
}

/** Resolve a stored choice to { id, ...preset }, and say why for the panel. */
export function resolvePreset(choice, gpuName = "") {
  const id = choice === "auto" ? autoPreset(gpuName) : choice;
  return { id, ...PRESETS[id] };
}
