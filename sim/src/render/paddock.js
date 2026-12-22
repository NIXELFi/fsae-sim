// The event round the course: team tents and trailers in the paddock, course
// workers with their flags, a timing stand and feather flags at the start,
// barriers and the odd stack of spare cones.
//
// Drawing only. Nothing here is in the physics, so nothing here may stand
// where a car could be expected to go: everything keeps CLEAR_M from every
// point of the course, and further where it is big.
//
// Course coordinates in (x, y); emitted in GL (x, height, -y), with the
// scenery program's surface kinds in `mat`.

const PLAIN = [-1, 0, 0], CLAD = [-1, 0, 4], PANE = [-1, 0, 5], CLOTH = [-1, 0, 8];
const CLEAR_M = 12;
const TENTS = [[0.55, 0.13, 0.22], [0.86, 0.66, 0.20], [0.88, 0.88, 0.86], [0.15, 0.16, 0.18], [0.17, 0.29, 0.58], [0.72, 0.14, 0.13], [0.16, 0.42, 0.27], [0.88, 0.88, 0.86]];
const SHIRTS = [[0.55, 0.13, 0.22], [0.20, 0.22, 0.26], [0.75, 0.75, 0.74], [0.18, 0.30, 0.55], [0.80, 0.60, 0.20], [0.30, 0.32, 0.30]];
const TROUSERS = [[0.18, 0.20, 0.26], [0.42, 0.38, 0.30], [0.12, 0.12, 0.13]];
const SKIN = [[0.78, 0.58, 0.46], [0.58, 0.41, 0.31], [0.40, 0.28, 0.21], [0.84, 0.66, 0.55]];
const HIVIS = [0.93, 0.48, 0.10], METAL = [0.62, 0.63, 0.65], TYRE = [0.10, 0.10, 0.11], WHITE = [0.86, 0.86, 0.85];

class Out {
  constructor(ground) { this.p = []; this.n = []; this.c = []; this.m = []; this.ground = ground; }
  /** Local frame at course (x, y) turned by `a`: u forward, v left, w up. */
  at(x, y, a) { this.o = [x, y, this.ground(x, y), Math.cos(a), Math.sin(a)]; return this; }
  P(u, v, w) { const [x, y, g, c, s] = this.o; return [x + u * c - v * s, g + w, -(y + u * s + v * c)]; }
  tri(a, b, c, col, mat) {
    const ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2], vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
    let x = uy * vz - uz * vy, y = uz * vx - ux * vz, z = ux * vy - uy * vx; const l = Math.hypot(x, y, z) || 1; x /= l; y /= l; z /= l;
    for (const q of [a, b, c]) { this.p.push(q[0], q[1], q[2]); this.n.push(x, y, z); this.c.push(col[0], col[1], col[2]); this.m.push(mat[0], mat[1], mat[2]); }
  }
  quad(a, b, c, d, col, mat = PLAIN) { this.tri(a, b, c, col, mat); this.tri(a, c, d, col, mat); }
  /** A box from (u0, v0, w0) to (u1, v1, w1); `taper` narrows the top. */
  box(u0, v0, w0, u1, v1, w1, col, mat = PLAIN, taper = 0) {
    const t = taper, B = [[u0, v0], [u1, v0], [u1, v1], [u0, v1]], T = [[u0 + t, v0 + t], [u1 - t, v0 + t], [u1 - t, v1 - t], [u0 + t, v1 - t]];
    for (let i = 0; i < 4; i++) { const j = (i + 1) % 4; this.quad(this.P(...B[i], w0), this.P(...B[j], w0), this.P(...T[j], w1), this.P(...T[i], w1), col, mat); }
    this.quad(this.P(...T[0], w1), this.P(...T[1], w1), this.P(...T[2], w1), this.P(...T[3], w1), col, mat);
  }
  /** A round post or barrel along w, or a wheel along v with `axle`. */
  tube(u, v, w, r0, r1, len, col, seg = 8, axle = false, mat = PLAIN) {
    const ring = (k, r, t) => { const a = (k / seg) * 6.2832; return axle ? this.P(u + Math.cos(a) * r, v + t, w + Math.sin(a) * r) : this.P(u + Math.cos(a) * r, v + Math.sin(a) * r, w + t); };
    const top = axle ? this.P(u, v + len, w) : this.P(u, v, w + len), bot = axle ? this.P(u, v, w) : null;
    for (let k = 0; k < seg; k++) {
      this.quad(ring(k, r0, 0), ring(k + 1, r0, 0), ring(k + 1, r1, len), ring(k, r1, len), col, mat);
      this.tri(top, ring(k, r1, len), ring(k + 1, r1, len), col, mat);
      if (bot) this.tri(bot, ring(k + 1, r0, 0), ring(k, r0, 0), col, mat);
    }
  }
  /** Smooth-shaded skin over rows of points; `row(i, k)` gives a local point. */
  skin(rows, seg, row, col) {
    const pt = [], C = [];
    for (let i = 0; i < rows; i++) { const r = []; for (let k = 0; k < seg; k++) r.push(this.P(...row(i, (k / seg) * 6.2832))); pt.push(r); C.push([0, 1, 2].map((q) => r.reduce((t, p) => t + p[q], 0) / seg)); }
    // Out from the row's middle, leaned by how the rows step.
    const nor = pt.map((r, i) => r.map((p, k) => {
      const A = pt[Math.max(0, i - 1)][k], B = pt[Math.min(rows - 1, i + 1)][k], D = r[(k + 1) % seg], E = r[(k + seg - 1) % seg];
      const u = [B[0] - A[0], B[1] - A[1], B[2] - A[2]], v = [D[0] - E[0], D[1] - E[1], D[2] - E[2]];
      let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
      const l = Math.hypot(...n) || 1, s = n[0] * (p[0] - C[i][0]) + n[1] * (p[1] - C[i][1]) + n[2] * (p[2] - C[i][2]) < 0 ? -1 : 1;
      return n.map((q) => (q * s) / l);
    }));
    const put = (i, k) => { this.p.push(...pt[i][k]); this.n.push(...nor[i][k]); this.c.push(...col); this.m.push(...PLAIN); };
    for (let i = 0; i + 1 < rows; i++) for (let k = 0; k < seg; k++) {
      const j = (k + 1) % seg, w = [[i, k], [i, j], [i + 1, j], [i, k], [i + 1, j], [i + 1, k]];
      // The scenery shader lights a back face from behind, so wind outward.
      const g = (a, b, c) => { const A = pt[a[0]][a[1]], B = pt[b[0]][b[1]], D = pt[c[0]][c[1]], n = nor[a[0]][a[1]]; const u = B.map((q, z) => q - A[z]), v = D.map((q, z) => q - A[z]); return (u[1] * v[2] - u[2] * v[1]) * n[0] + (u[2] * v[0] - u[0] * v[2]) * n[1] + (u[0] * v[1] - u[1] * v[0]) * n[2]; };
      for (const t of [w.slice(0, 3), w.slice(3)]) { if (g(...t) < 0) t.reverse(); for (const q of t) put(...q); }
    }
  }
  /** Upright loft: rings of [u, v, w, radius along u, radius along v]. */
  loft(R, col, seg = 8) { this.skin(R.length, seg, (i, a) => [R[i][0] + Math.cos(a) * R[i][3], R[i][1] + Math.sin(a) * R[i][4], R[i][2]], col); }
  /** Loft lying along u: rings of [u, v, w, radius along v, radius along w]. */
  loftU(R, col, seg = 8) { this.skin(R.length, seg, (i, a) => [R[i][0], R[i][1] + Math.cos(a) * R[i][3], R[i][2] + Math.sin(a) * R[i][4]], col); }
  /** A round bar between two local points. */
  limb(a, b, r0, r1, col, seg = 6) {
    const d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], l = Math.hypot(...d) || 1, D = d.map((q) => q / l);
    const e = Math.abs(D[2]) < 0.8 ? [0, 0, 1] : [1, 0, 0];
    let p = [D[1] * e[2] - D[2] * e[1], D[2] * e[0] - D[0] * e[2], D[0] * e[1] - D[1] * e[0]]; const pl = Math.hypot(...p); p = p.map((q) => q / pl);
    const q = [D[1] * p[2] - D[2] * p[1], D[2] * p[0] - D[0] * p[2], D[0] * p[1] - D[1] * p[0]];
    this.skin(2, seg, (i, t) => [0, 1, 2].map((k) => (i ? b : a)[k] + (p[k] * Math.cos(t) + q[k] * Math.sin(t)) * (i ? r1 : r0)), col);
  }
  /** Flag cloth in strips from the pole edge (a, b) to the free edge (c, d):
   *  the second number of `mat` is how far out it is, which is how far the
   *  vertex shader lets it swing. */
  cloth(a, b, c, d, n, col, w0 = 0, w1 = 1) {
    const mix = (p, q, t) => p.map((v, i) => v + (q[i] - v) * t);
    const put = (p, w) => { this.p.push(...p); this.c.push(...col); this.m.push(-1, w, 8); };
    const A = this.P(...a), B = this.P(...b), C = this.P(...c), u = B.map((v, i) => v - A[i]), v = C.map((q, i) => q - A[i]);
    const N = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]], l = Math.hypot(...N) || 1;
    for (let i = 0; i < n; i++) {
      const s = i / n, t = (i + 1) / n, ws = w0 + (w1 - w0) * s, wt = w0 + (w1 - w0) * t;
      const p0 = this.P(...mix(a, c, s)), p1 = this.P(...mix(b, d, s)), q0 = this.P(...mix(a, c, t)), q1 = this.P(...mix(b, d, t));
      put(p0, ws); put(p1, ws); put(q1, wt); put(p0, ws); put(q1, wt); put(q0, wt);
      for (let k = 0; k < 6; k++) this.n.push(N[0] / l, N[1] / l, N[2] / l);
    }
  }
}

/** A person, lofted: shoes, legs, a trunk with shoulders, bent arms, a head. */
function person(o, x, y, a, rand, { shirt, flag = null } = {}) {
  const pick = (l) => l[Math.floor(rand() * l.length)];
  const h = 0.94 + rand() * 0.12, tr = pick(TROUSERS), sk = pick(SKIN), sh = shirt ?? pick(SHIRTS), dark = [0.10, 0.10, 0.11];
  const Z = (r) => r.map(([u, v, w, ru, rv]) => [u, v, w * h, ru, rv]);
  o.at(x, y, a);
  const lean = (rand() - 0.5) * 0.06, stance = 0.02 + rand() * 0.05;
  for (const s of [-1, 1]) {
    const st = s * stance, f = s * (rand() - 0.3) * 0.10;
    o.loft(Z([[f + 0.05, s * 0.11 + st, 0, 0.13, 0.05], [f + 0.04, s * 0.11 + st, 0.07, 0.11, 0.048], [f, s * 0.11 + st, 0.11, 0.05, 0.045]]), dark, 6);
    o.loft(Z([[f, s * 0.11 + st, 0.09, 0.058, 0.055], [f + 0.02, s * 0.105 + st * 0.5, 0.48, 0.066, 0.062], [0, s * 0.09, 0.90, 0.10, 0.088]]), tr, 7);
  }
  o.loft(Z([[0, 0, 0.86, 0.105, 0.155], [0, 0, 1.02, 0.098, 0.140], [lean, 0, 1.26, 0.120, 0.178], [lean, 0, 1.40, 0.100, 0.190], [lean, 0, 1.46, 0.060, 0.085]]), sh, 9);
  const L = lean;
  const arm = (s, el, ha) => {
    const S = [L, s * 0.195, 1.40];
    o.limb([S[0], S[1], S[2] * h], [el[0], el[1], el[2] * h], 0.056, 0.046, sh);
    o.limb([el[0], el[1], el[2] * h], [ha[0], ha[1], ha[2] * h], 0.040, 0.034, sk);
  };
  const pose = rand();
  for (const s of [-1, 1]) {
    if (flag && s < 0) arm(s, [0.14, -0.33, 1.16], [0.36, -0.43, 1.14]);
    else if (pose < 0.35) arm(s, [0.06, s * 0.27, 1.12], [0.22, -s * 0.02, 1.14 + s * 0.03]);        // arms folded
    else if (pose < 0.55) arm(s, [-0.08, s * 0.37, 1.13], [0.02, s * 0.19, 0.97]);                    // hands on hips
    else arm(s, [-0.02, s * 0.26, 1.12], [0.08, s * 0.25, 0.86]);
  }
  o.loft(Z([[L, 0, 1.44, 0.050, 0.050], [L, 0, 1.52, 0.050, 0.050]]), sk, 6);
  o.loft(Z([[L + 0.01, 0, 1.50, 0.045, 0.040], [L + 0.015, 0, 1.55, 0.085, 0.066], [L + 0.01, 0, 1.63, 0.100, 0.078], [L, 0, 1.70, 0.092, 0.074]]), sk, 8);
  const cap = rand() < 0.55, hat = cap ? pick(SHIRTS) : pick([[0.10, 0.08, 0.07], [0.24, 0.16, 0.10], [0.36, 0.27, 0.17]]);
  o.loft(Z([[L - 0.012, 0, 1.645, 0.104, 0.084], [L - 0.012, 0, 1.70, 0.100, 0.082], [L - 0.012, 0, 1.745, 0.066, 0.055], [L - 0.012, 0, 1.76, 0.01, 0.01]]), hat, 8);
  if (cap) o.quad(o.P(L + 0.07, -0.065, 1.665 * h), o.P(L + 0.185, -0.045, 1.65 * h), o.P(L + 0.185, 0.045, 1.65 * h), o.P(L + 0.07, 0.065, 1.665 * h), hat);
  if (flag) {
    o.tube(0.36, -0.43, 0.62 * h, 0.012, 0.012, 1.25, METAL, 5);
    o.cloth([0.36, -0.43, 1.42 * h], [0.36, -0.43, 1.84 * h], [0.86, -0.62, 1.34 * h], [0.88, -0.60, 1.76 * h], 5, flag);
  }
}

/** A formula car on its stands: enough of one to read as such from the course. */
function parkedCar(o, x, y, a, col) {
  o.at(x, y, a);
  const B = [0.07, 0.07, 0.08];
  o.loftU([[1.55, 0, 0.30, 0.05, 0.05], [1.15, 0, 0.32, 0.13, 0.12], [0.45, 0, 0.36, 0.23, 0.19], [-0.10, 0, 0.38, 0.29, 0.24], [-0.55, 0, 0.40, 0.27, 0.26], [-1.15, 0, 0.38, 0.17, 0.18]], col, 10);
  o.box(-0.62, -0.62, 0.16, 0.05, -0.27, 0.48, col, PLAIN, 0.05); o.box(-0.62, 0.27, 0.16, 0.05, 0.62, 0.48, col, PLAIN, 0.05);
  for (const u of [0.80, -0.78]) for (const s of [-1, 1]) {
    o.tube(u, s > 0 ? 0.50 : -0.69, 0.23, 0.23, 0.23, 0.19, TYRE, 14, true);
    o.tube(u, s > 0 ? 0.685 : -0.70, 0.23, 0.13, 0.13, 0.015, METAL, 10, true);
    for (const z of [0.16, 0.32]) o.limb([u - 0.14, s * 0.18, z], [u, s * 0.52, z], 0.011, 0.011, B, 4);
  }
  for (const [u, z, c] of [[1.42, 0.07, 0.34], [-1.28, 0.86, 0.30], [-1.38, 1.00, 0.22]]) o.box(u - c / 2, u > 0 ? -0.62 : -0.50, z, u + c / 2, u > 0 ? 0.62 : 0.50, z + 0.025, B);
  for (const s of [-1, 1]) { o.box(-1.50, s * 0.50 - 0.008, 0.68, -1.10, s * 0.50 + 0.008, 1.10, col); o.limb([-1.15, s * 0.12, 0.42], [-1.28, s * 0.22, 0.86], 0.012, 0.012, B, 4); o.limb([-0.48, s * 0.24, 0.42], [-0.52, s * 0.10, 1.06], 0.016, 0.016, B, 5); }
  o.limb([-0.52, -0.10, 1.06], [-0.52, 0.10, 1.06], 0.016, 0.016, B, 5);
}

function tent(o, x, y, a, col, rand) {
  const s = 1.52, e = 2.15, t = 3.15;
  o.at(x, y, a);
  for (const u of [-s, s]) for (const v of [-s, s]) o.box(u - 0.025, v - 0.025, 0, u + 0.025, v + 0.025, e, METAL);
  const C = [[-s, -s], [s, -s], [s, s], [-s, s]], ap = o.P(0, 0, t);
  for (let i = 0; i < 4; i++) {
    const p = C[i], q = C[(i + 1) % 4], k = 1.04;
    o.tri(o.P(p[0] * k, p[1] * k, e), o.P(q[0] * k, q[1] * k, e), ap, col, CLOTH);
    o.quad(o.P(p[0] * k, p[1] * k, e - 0.26), o.P(q[0] * k, q[1] * k, e - 0.26), o.P(q[0] * k, q[1] * k, e), o.P(p[0] * k, p[1] * k, e), col, CLOTH);
  }
  // A folding table, a toolbox, sometimes a set of slicks.
  if (rand() < 0.8) { o.box(-1.1, 0.75, 0.70, 0.8, 1.35, 0.74, [0.80, 0.80, 0.78]); for (const u of [-1.0, 0.7]) o.box(u, 0.8, 0, u + 0.04, 1.3, 0.70, METAL); }
  if (rand() < 0.7) o.box(-1.3, -1.25, 0, -0.55, -0.75, 0.95, rand() < 0.5 ? [0.66, 0.11, 0.10] : [0.13, 0.14, 0.16]);
  if (rand() < 0.5) for (let k = 0; k < 4; k++) o.tube(1.05, -1.05, k * 0.20, 0.225, 0.225, 0.185, TYRE, 10);
}

function trailer(o, x, y, a, col, rand) {
  const L = 5.6 + rand() * 1.8, w = 1.22, h = 2.55;
  o.at(x, y, a);
  o.box(-L / 2, -w, 0.42, L / 2, w, h, col, CLAD);
  // The V nose, the tongue, a stripe, the side door and the wheels.
  o.quad(o.P(L / 2, -w, 0.42), o.P(L / 2 + 0.7, 0, 0.42), o.P(L / 2 + 0.7, 0, h - 0.1), o.P(L / 2, -w, h), col, CLAD);
  o.quad(o.P(L / 2 + 0.7, 0, 0.42), o.P(L / 2, w, 0.42), o.P(L / 2, w, h), o.P(L / 2 + 0.7, 0, h - 0.1), col, CLAD);
  o.box(L / 2, -0.06, 0.40, L / 2 + 1.7, 0.06, 0.50, TYRE);
  const str = TENTS[Math.floor(rand() * TENTS.length)];
  for (const s of [-1, 1]) {
    const v = s * (w + 0.012);
    o.quad(o.P(-L / 2, v, 0.86), o.P(L / 2, v, 0.86), o.P(L / 2, v, 1.16), o.P(-L / 2, v, 1.16), str);
    for (const u of [-0.95, -0.15]) { o.tube(u, s > 0 ? w - 0.16 : -w - 0.03, 0.34, 0.34, 0.34, 0.19, TYRE, 12, true); o.tube(u, s > 0 ? w + 0.02 : -w - 0.045, 0.34, 0.17, 0.17, 0.03, METAL, 8, true); }
  }
}

function truck(o, x, y, a, rand) {
  const col = [[0.80, 0.80, 0.80], [0.12, 0.13, 0.15], [0.46, 0.10, 0.11], [0.20, 0.27, 0.40], [0.42, 0.43, 0.45]][Math.floor(rand() * 5)];
  const w = 0.98;
  o.at(x, y, a);
  o.box(-2.85, -w, 0.48, 2.85, w, 0.98, col, PLAIN, 0.02);
  o.box(1.15, -w + 0.03, 0.98, 2.80, w - 0.03, 1.16, col, PLAIN, 0.06);           // bonnet
  o.box(-0.95, -w + 0.04, 0.98, 1.35, w - 0.04, 1.80, [0.07, 0.09, 0.11], PANE, 0.17);   // glass
  o.box(-0.76, -w + 0.21, 1.79, 1.17, w - 0.21, 1.84, col);
  for (const s of [-1, 1]) o.box(-2.85, s > 0 ? w - 0.07 : -w, 0.98, -0.95, s > 0 ? w : -w + 0.07, 1.28, col);
  o.box(-2.85, -w, 0.98, -2.78, w, 1.28, col);
  for (const u of [-1.80, 1.85]) for (const s of [-1, 1]) { o.tube(u, s > 0 ? w - 0.22 : -w - 0.02, 0.39, 0.39, 0.39, 0.24, TYRE, 14, true); o.tube(u, s > 0 ? w + 0.02 : -w - 0.03, 0.39, 0.23, 0.23, 0.02, METAL, 10, true); }
  o.box(2.85, -0.72, 0.62, 2.88, 0.72, 0.92, [0.16, 0.16, 0.17]);
}

function feather(o, x, y, a, col) {
  o.at(x, y, a);
  o.tube(0, 0, 0, 0.03, 0.015, 4.2, METAL, 5);
  o.box(-0.35, -0.35, 0, 0.35, 0.35, 0.05, TYRE);
  const e = [[0.55, 1.0], [0.72, 1.8], [0.74, 2.7], [0.62, 3.5], [0.12, 4.2]];
  for (let i = 0; i + 1 < e.length; i++) o.cloth([0.02, 0, e[i][1]], [0.02, 0, e[i + 1][1]], [e[i][0], 0.05, e[i][1]], [e[i + 1][0], 0.05, e[i + 1][1]], 4, col);
}

function barrier(o, x, y, a, col) {
  o.at(x, y, a);
  const H = [[0.24, 0], [0.24, 0.14], [0.10, 0.42], [0.07, 0.86]];
  for (const s of [-1, 1]) for (let i = 0; i < 3; i++) {
    const [d0, z0] = H[i], [d1, z1] = H[i + 1];
    o.quad(o.P(-0.95, s * d0, z0), o.P(0.95, s * d0, z0), o.P(0.95, s * d1, z1), o.P(-0.95, s * d1, z1), col);
  }
  o.quad(o.P(-0.95, -0.07, 0.86), o.P(0.95, -0.07, 0.86), o.P(0.95, 0.07, 0.86), o.P(-0.95, 0.07, 0.86), col);
  for (const u of [-0.95, 0.95]) o.quad(o.P(u, -0.24, 0), o.P(u, 0.24, 0), o.P(u, 0.07, 0.86), o.P(u, -0.07, 0.86), col);
}

/**
 * @param track  the course: center [[x, y]], heading, closed
 * @param open   (x, y, r) => is there clear pavement for r metres round here
 * @param ground (x, y) => drawn ground height
 * @param rand   seeded
 */
export function buildPaddock(track, open, ground, rand) {
  const o = new Out(ground), C = track.center, n = C.length;
  // Distance to the course, from a coarse hash of its centreline.
  const G = 25, grid = new Map(), key = (x, y) => Math.floor(x / G) * 65536 + Math.floor(y / G);
  for (const [x, y] of C) { const k = key(x, y); if (!grid.has(k)) grid.set(k, []); grid.get(k).push([x, y]); }
  /** Metres to the course, exact out to 50, "far" beyond. */
  const near = (x, y) => {
    let d = 1e9;
    for (let i = -2; i <= 2; i++) for (let j = -2; j <= 2; j++) for (const [a, b] of grid.get(key(x + i * G, y + j * G)) ?? []) d = Math.min(d, Math.hypot(a - x, b - y));
    return d;
  };
  const taken = [];
  const free = (x, y, r) => near(x, y) > CLEAR_M + r && open(x, y, r) && !taken.some((t) => Math.hypot(t[0] - x, t[1] - y) < t[2] + r);
  const claim = (x, y, r) => taken.push([x, y, r]);
  const pick = (l) => l[Math.floor(rand() * l.length)];
  // Where things went, [x, y, heading]: for the console and the shot tool.
  const spots = { pits: null, worker: null };
  const stats = { spots, tents: 0, people: 0, trailers: 0, workers: 0 };

  if (!track.freeRoam) {
    // ---- the start: a timing stand under a tent, flags, a few people ----
    const h = track.heading[0], [sx, sy] = C[0];
    for (const side of [1, -1]) {
      const off = CLEAR_M + 6, x = sx - Math.sin(h) * off * side, y = sy + Math.cos(h) * off * side;
      if (!free(x, y, 3)) continue;
      claim(x, y, 6);
      const face = h - side * Math.PI / 2;
      tent(o, x, y, face, TENTS[0], rand); tent(o, x + Math.cos(h) * 3.2, y + Math.sin(h) * 3.2, face, TENTS[1], rand); stats.tents += 2;
      for (let k = 0; k < 6; k++) { person(o, x + Math.cos(h) * (k * 1.3 - 2.5) + Math.cos(face) * (1.9 + rand()), y + Math.sin(h) * (k * 1.3 - 2.5) + Math.sin(face) * (1.9 + rand()), face + (rand() - 0.5), rand, k < 2 ? { shirt: HIVIS } : {}); stats.people++; }
      for (let k = 0; k < 4; k++) { const d = 7 + k * 4.5; if (near(x + Math.cos(h) * d, y + Math.sin(h) * d) > CLEAR_M) feather(o, x + Math.cos(h) * d, y + Math.sin(h) * d, h, TENTS[k % 2]); }
      break;
    }
    // ---- course workers: every ~85 m, behind a barrier, by the outside ----
    const step = Math.max(1, Math.round(85 / Math.max(0.1, (track.s?.[n - 1] ?? n) / n)));
    for (let i = Math.floor(step * 0.6); i < n; i += step) {
      const a = track.heading[i], [cx, cy] = C[i];
      for (const side of rand() < 0.5 ? [1, -1] : [-1, 1]) {
        const d = CLEAR_M + 2.5, x = cx - Math.sin(a) * d * side, y = cy + Math.cos(a) * d * side;
        if (!free(x, y, 1.2)) continue;
        claim(x, y, 4);
        const face = Math.atan2(cy - y, cx - x);
        person(o, x, y, face, rand, { shirt: HIVIS, flag: rand() < 0.5 ? [0.88, 0.74, 0.10] : [0.80, 0.12, 0.10] });
        for (const v of [-1, 1]) barrier(o, x + Math.cos(face) * 1.2 - Math.sin(face) * v, y + Math.sin(face) * 1.2 + Math.cos(face) * v, face + Math.PI / 2, v < 0 ? [0.88, 0.40, 0.10] : WHITE);
        o.at(x - Math.cos(face) * 0.6, y - Math.sin(face) * 0.6, face); o.tube(0, 0.5, 0, 0.09, 0.09, 0.5, [0.78, 0.10, 0.09], 8);
        for (let k = 0; k < 4; k++) o.tube(0, -0.7, k * 0.09, 0.145, 0.03, 0.42, [0.90, 0.33, 0.07], 10);
        stats.workers++;
        spots.worker ??= [x, y, face];
        break;
      }
    }
  }

  // ---- the pits: rows of bays -- a tent, a trailer behind it, sometimes the
  // truck -- wherever there is a block of clear pavement near the course ----
  const xs = C.map((p) => p[0]), ys = C.map((p) => p[1]);
  const x0 = Math.min(...xs) - 110, x1 = Math.max(...xs) + 110, y0 = Math.min(...ys) - 110, y1 = Math.max(...ys) + 110;
  let rows = 0;
  for (let t = 0; t < 900 && rows < 9; t++) {
    const x = x0 + rand() * (x1 - x0), y = y0 + rand() * (y1 - y0), d = near(x, y);
    if (d < 26 && !track.freeRoam) continue;
    if (!free(x, y, 11)) continue;
    // Lined up with the lot, not scattered at every angle.
    const a = (track.freeRoam ? 0 : Math.round(track.heading[0] / (Math.PI / 2)) * (Math.PI / 2)) + (rand() < 0.5 ? 0 : Math.PI);
    const c = Math.cos(a), s = Math.sin(a), bays = 3 + Math.floor(rand() * 4);
    let placed = 0;
    for (let k = 0; k < bays; k++) {
      const v = (k - (bays - 1) / 2) * 5.4, bx = x - s * v, by = y + c * v;
      if (!free(bx, by, 5.5)) continue;
      const col = pick(TENTS);
      tent(o, bx + c * 2.6, by + s * 2.6, a, col, rand); stats.tents++;
      if (rand() < 0.6) parkedCar(o, bx + c * 2.7, by + s * 2.7, a, pick(TENTS));
      if (rand() < 0.45) { tent(o, bx + c * 5.7, by + s * 5.7, a, col, rand); stats.tents++; }
      if (rand() < 0.75) { trailer(o, bx - c * 2.9, by - s * 2.9, a + Math.PI, rand() < 0.7 ? WHITE : [0.20, 0.21, 0.23], rand); stats.trailers++; }
      else truck(o, bx - c * 2.4, by - s * 2.4, a + Math.PI, rand);
      if (rand() < 0.35) feather(o, bx + c * 4.4 - s * 2.2, by + s * 4.4 + c * 2.2, a + 1.57, col);
      for (let q = Math.floor(rand() * 4); q > 0; q--) { person(o, bx + c * (1.4 + rand() * 4.4) - s * (rand() - 0.5) * 4, by + s * (1.4 + rand() * 4.4) + c * (rand() - 0.5) * 4, rand() * 6.28, rand, { shirt: rand() < 0.7 ? col : undefined }); stats.people++; }
      placed++;
    }
    if (placed) spots.pits ??= [x, y, a];
    if (placed) { claim(x, y, 10 + bays * 2); rows++; }
  }
  return { p: o.p, n: o.n, c: o.c, m: o.m, stats };
}
