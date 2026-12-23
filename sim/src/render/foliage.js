// Trees and long grass as alpha cards off the foliage atlas (worldtex.js),
// and the chunking that lets a kilometre of scenery be culled to the view.
//
// A tree near the course is a trunk, a dark inner core that stops you seeing
// clean through it, and a shell of leaf cards whose normals point out of the
// crown, so it lights as one round soft thing. In the far woods a tree is two
// crossed pictures of one: four triangles.

import { FOLIAGE_UV } from "./worldtex.js";

const BROAD = [[0.245, 0.305, 0.178], [0.225, 0.290, 0.176], [0.198, 0.265, 0.165], [0.262, 0.315, 0.186], [0.236, 0.282, 0.172], [0.278, 0.312, 0.186]];
const PINE = [[0.19, 0.31, 0.19], [0.17, 0.28, 0.18], [0.22, 0.33, 0.18], [0.18, 0.30, 0.23]];
const TUFT = [[0.29, 0.35, 0.16], [0.33, 0.36, 0.19], [0.26, 0.33, 0.15], [0.39, 0.38, 0.24]];
const BARK = [0.27, 0.22, 0.17];

const mul = (c, k) => [c[0] * k, c[1] * k, c[2] * k];
const unit = (x, y, z) => { const l = Math.hypot(x, y, z) || 1; return [x / l, y / l, z / l]; };

export class Foliage {
  constructor() { this.p = []; this.n = []; this.c = []; this.uv = []; }

  /** A quad centred at `o`, half-extents along `r` and `u` (vectors). `nf`
   *  gives the normal at a corner; the sway grows with the corner's height. */
  card(o, r, u, cell, nf, col, sway, colLow = col) {
    const P = (a, b) => [o[0] + r[0] * a + u[0] * b, o[1] + r[1] * a + u[1] * b, o[2] + r[2] * a + u[2] * b];
    const [u0, v0, u1, v1] = cell;
    const V = [[P(-1, -1), u0, v1, colLow], [P(1, -1), u1, v1, colLow], [P(1, 1), u1, v0, col], [P(-1, 1), u0, v0, col]];
    const sw = Array.isArray(sway) ? sway : [sway, sway];
    for (const k of [0, 1, 2, 0, 2, 3]) {
      const [q, a, b, c] = V[k], n = nf(q);
      this.p.push(q[0], q[1], q[2]); this.n.push(n[0], n[1], n[2]); this.c.push(c[0], c[1], c[2]);
      this.uv.push(a, b, k < 2 ? sw[0] : sw[1]);
    }
  }

  get count() { return this.p.length / 3; }
  mesh() {
    return { position: new Float32Array(this.p), normal: new Float32Array(this.n), color: new Float32Array(this.c), uv3: new Float32Array(this.uv), count: this.count };
  }
}

/** Broadleaf at (x, z), height h, standing on y = g. Trunk and core go to `b`
 *  (an envmesh Builder), the leaves to `f`. */
export function broadleaf(b, f, x, g, z, h, rand) {
  const tone = 0.88 + rand() * 0.24, base = mul(BROAD[Math.floor(rand() * BROAD.length)], tone);
  const R = h * (0.27 + rand() * 0.09), Ry = h * (0.36 + rand() * 0.05), yC = g + h - Ry;
  const ph = rand() * 6.28;
  b.frustums(x, z, [[g - 0.4, h * 0.034 + 0.10], [g + h * 0.10, h * 0.022 + 0.06], [yC + Ry * 0.2, h * 0.010 + 0.03]], 6, ph,
    (y) => mul(BARK, 0.75 + 0.35 * Math.min(1, (y - g) / (h * 0.3))));
  b.ellipsoid(x, yC, z, R * 0.62, Ry * 0.66, R * 0.62, 7, 4, ph, (ny) => mul(base, 0.30 + 0.14 * ny));
  // Clumps on the crown's surface, each a few cards at odd angles.
  const n = 13 + Math.floor(h * 0.7);
  const centre = [x, yC - Ry * 0.25, z];
  for (let k = 0; k < n; k++) {
    // Even cover of the sphere (golden angle), roughened.
    const t = (k + 0.5) / n, el = 1 - 1.72 * t, az = k * 2.39996 + rand() * 0.7, rr = Math.sqrt(Math.max(0, 1 - el * el));
    const out = 0.66 + 0.26 * rand();
    const o = [x + Math.cos(az) * rr * R * out, yC + el * Ry * out, z + Math.sin(az) * rr * R * out];
    const s = R * (0.46 + 0.22 * rand());
    const ao = 0.62 + 0.42 * Math.max(0, Math.min(1, (o[1] - (yC - Ry)) / (1.7 * Ry)));
    const col = mul(base, ao * (0.90 + 0.22 * rand())), low = mul(col, 0.80);
    const nf = (q) => unit((q[0] - centre[0]) / R, (q[1] - centre[1]) / Ry + 0.25, (q[2] - centre[2]) / R);
    const a0 = rand() * 3.14;
    for (let j = 0; j < 2; j++) {
      const a = a0 + j * 1.57 + (rand() - 0.5) * 0.5, lean = (rand() - 0.5) * 0.9;
      const ca = Math.cos(a), sa = Math.sin(a), cl = Math.cos(lean), sl = Math.sin(lean);
      f.card(o, [ca * s, 0, sa * s], [-sa * sl * s, cl * s * 0.92, ca * sl * s], FOLIAGE_UV.leaves, nf, col, 0.05 + h * 0.004, low);
    }
  }
}

/** Conifer: whorls of drooping boughs round a dark core. */
export function conifer(b, f, x, g, z, h, rand) {
  const base = mul(PINE[Math.floor(rand() * PINE.length)], 0.88 + rand() * 0.24);
  const R = h * (0.17 + rand() * 0.05), y0 = g + h * (0.08 + rand() * 0.06);
  const ph = rand() * 6.28;
  b.frustums(x, z, [[g - 0.4, h * 0.022 + 0.08], [g + h * 0.9, 0.04]], 6, ph, () => mul(BARK, 0.85));
  b.cone(x, y0 + h * 0.05, z, R * 0.46, h * 0.80, 7, ph, mul(base, 0.42), mul(base, 0.25));
  const whorls = 7 + Math.floor(h * 0.25);
  for (let k = 0; k < whorls; k++) {
    const t = k / whorls, y = y0 + (g + h - y0) * Math.pow(t, 0.92), L = R * (1 - t) * (0.92 + 0.25 * rand()) + 0.18;
    const n = t > 0.75 ? 4 : 6;
    for (let i = 0; i < n; i++) {
      const a = ph + k * 0.9 + (i / n) * 6.283 + (rand() - 0.5) * 0.4, ca = Math.cos(a), sa = Math.sin(a);
      const droop = -0.30 - 0.25 * (1 - t) + (rand() - 0.5) * 0.15, roll = i % 2 ? 0.75 : -0.75;
      const half = L * 0.56, w = L * 0.50 + 0.10;
      const o = [x + ca * half, y + droop * half, z + sa * half];
      const col = mul(base, (0.72 + 0.42 * t) * (0.88 + 0.24 * rand()));
      f.card(o, [ca * half, droop * half, sa * half], [-sa * w * Math.sin(roll), w * Math.cos(roll), ca * w * Math.sin(roll)], FOLIAGE_UV.bough,
        (q) => unit(q[0] - x, L * 0.55 + (q[1] - y) * 0.6, q[2] - z), col, 0.02 + h * 0.002, mul(col, 0.75));
    }
  }
  // The leader: one upright pair for the tip.
  for (const a of [ph, ph + 1.57]) f.card([x, g + h * 0.93, z], [Math.cos(a) * h * 0.045, 0, Math.sin(a) * h * 0.045], [0, h * 0.10, 0], FOLIAGE_UV.pine, () => [0, 1, 0], base, 0.03);
}

/** A far tree: two crossed pictures of one. */
export function farTree(f, x, g, z, h, rand, tint = null) {
  const r = rand(), pine = r < 0.22, kind = pine ? FOLIAGE_UV.pine : r < 0.40 ? FOLIAGE_UV.poplar : FOLIAGE_UV.broad;
  let col = pine ? PINE[Math.floor(rand() * PINE.length)] : BROAD[Math.floor(rand() * BROAD.length)];
  if (tint) col = [col[0] * 0.6 + tint[0] * 0.5, col[1] * 0.6 + tint[1] * 0.5, col[2] * 0.6 + tint[2] * 0.4];
  col = mul(col, 0.84 + rand() * 0.28);
  const w = h * (pine ? 0.62 : r < 0.40 ? 0.42 : 0.62) * (0.88 + 0.3 * rand()) * 0.78, a0 = rand() * 1.57;
  for (const a of [a0, a0 + 1.57]) {
    f.card([x, g + h * 0.47, z], [Math.cos(a) * w, 0, Math.sin(a) * w], [0, h * 0.53, 0], kind,
      (q) => unit((q[0] - x) / w, 0.35 + (q[1] - g - h * 0.4) / h * 1.5, (q[2] - z) / w), col, [0, h * 0.008], mul(col, 0.62));
  }
}

/** A tuft of long grass, two crossed cards. */
export function tuft(f, x, g, z, h, rand) {
  const col = mul(TUFT[Math.floor(rand() * TUFT.length)], 0.85 + rand() * 0.3), w = h * (0.55 + rand() * 0.5), a0 = rand() * 1.57;
  for (const a of [a0, a0 + 1.57]) f.card([x, g + h * 0.46, z], [Math.cos(a) * w, 0, Math.sin(a) * w], [0, h * 0.5, 0], FOLIAGE_UV.tuft, () => [0, 1, 0], col, [0, h * 0.16], mul(col, 0.6));
}

/** A strip of the painted treeline from (x0, z0) to (x1, z1). `s` is metres
 *  along the ring, so consecutive strips join. */
export function treeline(f, x0, z0, x1, z1, y, h, s, tile, nx, nz, col) {
  const L = Math.hypot(x1 - x0, z1 - z0), [, v0, , v1] = FOLIAGE_UV.line;
  f.card([(x0 + x1) / 2, y + h / 2, (z0 + z1) / 2], [(x1 - x0) / 2, 0, (z1 - z0) / 2], [0, h / 2, 0],
    [s / tile, v0, (s + L) / tile, v1], () => unit(nx, 0.8, nz), col, 0, mul(col, 0.7));
}

/**
 * Sort a mesh's triangles into square cells of `size` metres, so a frame can
 * draw only the cells in view. Returns the same mesh with `chunks`: a first
 * vertex (or index), a count and a box for each.
 */
export function chunked(mesh, size) {
  const P = mesh.position, idx = mesh.index, nTri = (idx ? idx.length : P.length / 3) / 3;
  const at = idx ? (k) => idx[k] : (k) => k;
  const cells = new Map(), which = new Int32Array(nTri);
  for (let t = 0; t < nTri; t++) {
    const a = at(t * 3) * 3, b = at(t * 3 + 1) * 3, c = at(t * 3 + 2) * 3;
    const key = Math.floor((P[a] + P[b] + P[c]) / 3 / size) * 65536 + Math.floor((P[a + 2] + P[b + 2] + P[c + 2]) / 3 / size);
    let e = cells.get(key);
    if (!e) cells.set(key, e = { id: cells.size, n: 0, lo: [1e9, 1e9, 1e9], hi: [-1e9, -1e9, -1e9] });
    e.n++; which[t] = e.id;
    for (const v of [a, b, c]) for (let k = 0; k < 3; k++) { const w = P[v + k]; if (w < e.lo[k]) e.lo[k] = w; if (w > e.hi[k]) e.hi[k] = w; }
  }
  const list = [...cells.values()];
  let first = 0;
  for (const e of list) { e.first = first * 3; e.count = e.n * 3; e.w = first; first += e.n; }
  const order = new Uint32Array(nTri);
  for (let t = 0; t < nTri; t++) order[t] = list[which[t]].w++;
  const chunks = list.map(({ first: f, count, lo, hi }) => ({ first: f, count, lo, hi }));
  if (idx) {
    const out = new Uint32Array(idx.length);
    for (let t = 0; t < nTri; t++) { const o = order[t] * 3; out[o] = idx[t * 3]; out[o + 1] = idx[t * 3 + 1]; out[o + 2] = idx[t * 3 + 2]; }
    return { ...mesh, index: out, chunks };
  }
  const out = { ...mesh, chunks };
  for (const k of ["position", "normal", "color", "mat", "uv3"]) {
    const src = mesh[k];
    if (!src) continue;
    const dst = new Float32Array(src.length);
    for (let t = 0; t < nTri; t++) dst.set(src.subarray(t * 9, t * 9 + 9), order[t] * 9);
    out[k] = dst;
  }
  return out;
}

/** The same mesh in fewer bytes: normals and colours in four bytes each. */
export function packed(mesh) {
  const out = { ...mesh };
  for (const [k, T, s] of [["normal", Int8Array, 127], ["color", Uint8Array, 255]]) {
    const src = mesh[k];
    if (!(src instanceof Float32Array)) continue;
    const n = src.length / 3, dst = new T(n * 4), lo = T === Int8Array ? -127 : 0;
    for (let i = 0; i < n; i++) for (let q = 0; q < 3; q++) dst[i * 4 + q] = Math.max(lo, Math.min(s, Math.round(src[i * 3 + q] * s)));
    out[k] = dst;
  }
  return out;
}

/**
 * Take the thin things (kinds 13 and 14: poles, rails, cables) out of a mesh
 * into one of their own, `thin`, which is blended over the finished picture by
 * how much of each pixel it covers.
 */
export function splitThin(mesh) {
  const M = mesh.mat, n = mesh.count / 3;
  let t = 0;
  for (let i = 0; i < n; i++) if (M[i * 9 + 2] > 12.5) t++;
  if (!t) return mesh;
  const rest = { ...mesh, count: (n - t) * 3 }, thin = { count: t * 3 };
  for (const k of ["position", "normal", "color", "mat"]) {
    const src = mesh[k], a = rest[k] = new Float32Array((n - t) * 9), b = thin[k] = new Float32Array(t * 9);
    for (let i = 0, p = 0, q = 0; i < n; i++) { const v = src.subarray(i * 9, i * 9 + 9); if (M[i * 9 + 2] > 12.5) b.set(v, 9 * q++); else a.set(v, 9 * p++); }
  }
  rest.thin = thin;
  return rest;
}

/** The view frustum's side and near planes from a view-projection matrix. */
export function frustumPlanes(m, out) {
  const row = (i) => [m[i], m[4 + i], m[8 + i], m[12 + i]];
  const x = row(0), y = row(1), z = row(2), w = row(3);
  const set = (k, a, s) => { for (let i = 0; i < 4; i++) out[k * 4 + i] = w[i] + s * a[i]; };
  set(0, x, 1); set(1, x, -1); set(2, y, 1); set(3, y, -1); set(4, z, 1);
  return out;
}
export function boxVisible(pl, lo, hi) {
  for (let k = 0; k < 20; k += 4) {
    const a = pl[k], b = pl[k + 1], c = pl[k + 2];
    if (a * (a > 0 ? hi[0] : lo[0]) + b * (b > 0 ? hi[1] : lo[1]) + c * (c > 0 ? hi[2] : lo[2]) + pl[k + 3] < 0) return false;
  }
  return true;
}
