// The grandstands and the suite tower on the front straight at MIS.
//
// The lidar gives a stand as contours every 1.5 m, and stacking those drew a
// wedding cake. What they trace is simple, though: seating raked at one slope
// along a smooth curve. So the front and back edges were read off the contours
// once (site metres, the same frame as mis-site.json) and a stand is built
// from them as what it is -- a raked bowl, walls, a rail, flags along the top.
// The rows, aisles, tunnels and people are the scenery shader's (kind 3), which
// can filter them; as geometry they would crawl at any distance.

const SEATING = (x, r) => [x, r, 3];
const CONC = [-1, 0, 7], CLAD = [-1, 0, 4], CLOTH = (w) => [-1, w, 8];
const CONCRETE = [0.60, 0.60, 0.58], STEEL = [0.44, 0.46, 0.49], WHITE = [0.80, 0.80, 0.79], DARK = [0.16, 0.17, 0.19];
const FLAGS = [[0.55, 0.13, 0.22], [0.90, 0.72, 0.20], [0.86, 0.86, 0.85], [0.14, 0.25, 0.50]];
const STEP_M = 4, ROW_RISE_M = 0.42;

/** front/back: edge points from the north end to the south; top: height there. */
const STANDS = [
  { front: [[466.1, -883.4], [446, -919.2], [426.7, -950.9], [406.8, -985.8], [386.1, -1022], [367.1, -1057.7], [351.3, -1094], [337.4, -1129.5]],
    back: [[424.5, -853.5], [402, -889], [380, -921], [360, -957], [343, -993], [325, -1030], [306, -1076], [290, -1116]], top: [32.5, 33] },
  { front: [[343.2, -1129.1], [327.2, -1166.8], [313.8, -1204.7], [303.1, -1243.3], [294.4, -1282.6], [286.6, -1322.2], [278.9, -1365.7], [273.3, -1405.2], [269, -1444.9], [265.7, -1484.7], [264.2, -1524.4], [264, -1585.1]],
    back: [[312, -1121], [298.5, -1160], [286, -1199], [275.5, -1239], [266.5, -1279], [258.3, -1318], [250.5, -1361], [244.8, -1402], [240.5, -1443], [237.3, -1484], [235.7, -1524], [235.5, -1585.1]], top: [16.5, 16.5] },
  { front: [[275.3, -1683.9], [284, -1779]], back: [[237.5, -1690], [249, -1781]], top: [18, 18] },
  { front: [[287, -1787], [306.5, -1835], [331.5, -1880], [364, -1920], [406.5, -1957.5], [441.5, -1980], [465, -1992.5]],
    back: [[254, -1799], [274, -1860], [299, -1905], [344, -1955], [379, -1985], [424, -2010], [454, -2022.5]], top: [19.5, 18] },
];

/** Catmull-Rom through points, sampled at `n` even steps of its length. */
function curve(P, n) {
  const Q = [P[0].map((v, i) => 2 * v - P[1][i]), ...P, P[P.length - 1].map((v, i) => 2 * v - P[P.length - 2][i])], pts = [];
  for (let i = 1; i + 2 < Q.length; i++) for (let k = 0; k < 24; k++) {
    const t = k / 24;
    pts.push([0, 1].map((a) => 0.5 * (2 * Q[i][a] + (Q[i + 1][a] - Q[i - 1][a]) * t + (2 * Q[i - 1][a] - 5 * Q[i][a] + 4 * Q[i + 1][a] - Q[i + 2][a]) * t * t + (3 * Q[i][a] - Q[i - 1][a] - 3 * Q[i + 1][a] + Q[i + 2][a]) * t * t * t)));
  }
  pts.push(P[P.length - 1]);
  const d = [0]; for (let i = 1; i < pts.length; i++) d.push(d[i - 1] + Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]));
  const L = d[d.length - 1], out = []; let j = 0;
  for (let i = 0; i <= n; i++) {
    const s = (i / n) * L; while (j + 2 < d.length && d[j + 1] < s) j++;
    const f = (s - d[j]) / (d[j + 1] - d[j] || 1); out.push([0, 1].map((a) => pts[j][a] + (pts[j + 1][a] - pts[j][a]) * f));
  }
  out.length_m = L; return out;
}
const lerp = (a, b, t) => a.map((v, i) => v + (b[i] - v) * t);
const unit = (v) => { const l = Math.hypot(...v) || 1; return v.map((q) => q / l); };

/**
 * @param quad      (a, b, c, d, colour, mat, normals?) corners [x, y, z] in site
 *                  metres and absolute drawn height; mat one triple or four
 * @param groundAt  (x, y) => drawn ground height
 */
export function buildStands(quad, groundAt, rand) {
  let sections = 0;
  for (const S of STANDS) {
    const len = curve(S.front, 1).length_m, n = Math.max(4, Math.round(len / STEP_M));
    const F = curve(S.front, n), B = curve(S.back, n);
    let G = Infinity; for (const p of [...F, ...B]) G = Math.min(G, groundAt(p[0], p[1]));
    const gs = F.map((p) => groundAt(p[0], p[1])), soft = gs.map((_, i) => { let t = 0, c = 0; for (let k = -7; k <= 7; k++) if (gs[i + k] != null) { t += gs[i + k]; c++; } return t / c; });
    const st = [];
    for (let i = 0; i <= n; i++) {
      const f = F[i], b = B[i], top = G + S.top[0] + (S.top[1] - S.top[0]) * (i / n), g = gs[i];
      const lo = Math.max(soft[i] + 1.9, G + 1.6), into = unit([b[0] - f[0], b[1] - f[1]]), D = Math.hypot(b[0] - f[0], b[1] - f[1]);
      const rows = (top - lo) / ROW_RISE_M, rake = unit([-into[0] * (top - lo), -into[1] * (top - lo), D]);
      const at = (d, z) => [f[0] + into[0] * d, f[1] + into[1] * d, z];
      st.push({ f, b, g, gb: groundAt(b[0], b[1]), lo, top, into, D, rows, rake, at, s: (i / n) * len });
    }
    const out = (q, k) => [q.into[0] * k, q.into[1] * k, 0];
    for (let i = 0; i < n; i++) {
      const p = st[i], q = st[i + 1], up = [0, 0, 1];
      const strip = (A, Bq, col, mat, np, nq) => quad(A[0], Bq[0], Bq[1], A[1], col, mat, np && [np, nq, nq, np]);
      // Seating. Wound so that it faces up and toward the track.
      quad(p.at(0, p.lo), q.at(0, q.lo), q.at(q.D, q.top), p.at(p.D, p.top), CONCRETE,
        [SEATING(p.s, 0), SEATING(q.s, 0), SEATING(q.s, q.rows), SEATING(p.s, p.rows)], [p.rake, q.rake, q.rake, p.rake]);
      // The walk along the front, its wall, and a rail on it.
      strip([p.at(-2.2, p.lo), p.at(0, p.lo)], [q.at(-2.2, q.lo), q.at(0, q.lo)], CONCRETE, CONC, up, up);
      strip([p.at(-2.2, p.g - 1), p.at(-2.2, p.lo + 0.35)], [q.at(-2.2, q.g - 1), q.at(-2.2, q.lo + 0.35)], WHITE, CONC, out(p, -1), out(q, -1));
      strip([p.at(-2.2, p.lo + 0.35), p.at(-2.0, p.lo + 0.35)], [q.at(-2.2, q.lo + 0.35), q.at(-2.0, q.lo + 0.35)], CONCRETE, CONC, up, up);
      bar(quad, p.at(-2.1, p.lo + 1.15), q.at(-2.1, q.lo + 1.15), 0.045, STEEL);
      // The concourse at the top with its wind wall, and the back of it all:
      // cladding over a dark undercroft, between columns.
      strip([p.at(p.D, p.top), p.at(p.D + 3, p.top)], [q.at(q.D, q.top), q.at(q.D + 3, q.top)], CONCRETE, CONC, up, up);
      strip([p.at(p.D + 3, p.top), p.at(p.D + 3, p.top + 2.3)], [q.at(q.D + 3, q.top), q.at(q.D + 3, q.top + 2.3)], STEEL, CLAD, out(p, -1), out(q, -1));
      strip([q.at(q.D + 3.1, q.top - 5), q.at(q.D + 3.1, q.top + 2.3)], [p.at(p.D + 3.1, p.top - 5), p.at(p.D + 3.1, p.top + 2.3)], STEEL, CLAD, out(q, 1), out(p, 1));
      strip([p.at(p.D + 3, p.top + 2.3), p.at(p.D + 3.1, p.top + 2.3)], [q.at(q.D + 3, q.top + 2.3), q.at(q.D + 3.1, q.top + 2.3)], WHITE, CONC, up, up);
      strip([q.at(q.D + 0.5, q.gb - 1), q.at(q.D + 0.5, q.top - 5)], [p.at(p.D + 0.5, p.gb - 1), p.at(p.D + 0.5, p.top - 5)], DARK, CLAD, out(q, 1), out(p, 1));
      if (i % 2 === 0) post(quad, p.at(p.D + 2.8, 0), p.gb - 1, p.top - 4.9, 0.28, p.into, STEEL);
      // Flags along the top.
      if (i % 9 === 4) {
        const t = unit([q.f[0] - p.f[0], q.f[1] - p.f[1]]), base = p.at(p.D + 2.4, 0), z = p.top + 9.5, col = FLAGS[Math.floor(rand() * FLAGS.length)];
        post(quad, base, p.top, z, 0.06, p.into, WHITE);
        for (let k = 0; k < 6; k++) {
          const x = (w, h) => [base[0] + t[0] * w * 3.4, base[1] + t[1] * w * 3.4, z - 0.1 - h - w * 0.25], a = k / 6, b = (k + 1) / 6;
          quad(x(a, 2), x(b, 2), x(b, 0), x(a, 0), col, [CLOTH(a), CLOTH(b), CLOTH(b), CLOTH(a)]);
        }
      }
      sections++;
    }
    // The two ends: a wall that follows the rake, with a stringer along it.
    for (const [q, s] of [[st[0], 1], [st[n], -1]]) {
      const face = (a, b, c, d, col, mat) => (s > 0 ? quad(b, a, d, c, col, mat) : quad(a, b, c, d, col, mat));
      const m = 10;
      for (let k = 0; k < m; k++) {
        const d0 = (k / m) * q.D, d1 = ((k + 1) / m) * q.D, z = (d) => q.lo + (q.top - q.lo) * (d / q.D), g = (d) => q.g + (q.gb - q.g) * (d / q.D) - 1;
        face(q.at(d0, g(d0)), q.at(d1, g(d1)), q.at(d1, z(d1) + 0.9), q.at(d0, z(d0) + 0.9), STEEL, CLAD);
        bar(quad, q.at(d0, z(d0) + 0.95), q.at(d1, z(d1) + 0.95), 0.16, WHITE);
      }
      face(q.at(q.D, q.gb - 1), q.at(q.D + 3.1, q.gb - 1), q.at(q.D + 3.1, q.top + 2.3), q.at(q.D, q.top + 2.3), STEEL, CLAD);
    }
  }
  return sections;
}

/** Something slim from a to b, for the shader to widen (kind 13 or 14). */
function strip(quad, a, b, r, col, kind) {
  const m = [-r, 0, kind], q = [r, 0, kind], up = [0, 0, 1];
  quad(a, a, b, b, col, [m, q, q, m], [up, up, up, up]);
}
/** A square bar between two points. */
export function bar(quad, a, b, r, col, mat = [-1, 0, 0]) {
  if (r < 0.1 && Math.abs(b[2] - a[2]) < 0.5 * Math.hypot(b[0] - a[0], b[1] - a[1])) return strip(quad, a, b, r, col, 14);
  const t = unit([b[0] - a[0], b[1] - a[1], b[2] - a[2]]), n = unit([-t[1], t[0], 0]), u = [n[1] * t[2] - n[2] * t[1], n[2] * t[0] - n[0] * t[2], n[0] * t[1] - n[1] * t[0]].map((v) => -v);
  const c = (p, i) => { const s = [[-1, -1], [1, -1], [1, 1], [-1, 1]][i & 3]; return [0, 1, 2].map((k) => p[k] + (n[k] * s[0] + u[k] * s[1]) * r); };
  for (let i = 0; i < 4; i++) { const o = i === 0 ? u.map((v) => -v) : i === 1 ? n : i === 2 ? u : n.map((v) => -v); quad(c(a, i), c(b, i), c(b, i + 1), c(a, i + 1), col, mat, [o, o, o, o]); }
}
function post(quad, p, z0, z1, r, dir, col) {
  if (r < 0.2) return strip(quad, [p[0], p[1], z0], [p[0], p[1], z1], r, col, 13);
  const n = [dir[0] * r, dir[1] * r], t = [-dir[1] * r, dir[0] * r], C = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([a, b]) => [p[0] + n[0] * a + t[0] * b, p[1] + n[1] * a + t[1] * b]);
  for (let i = 0; i < 4; i++) { const a = C[i], b = C[(i + 1) % 4], o = unit([a[0] + b[0] - 2 * p[0], a[1] + b[1] - 2 * p[1], 0]); quad([...a, z0], [...b, z0], [...b, z1], [...a, z1], col, [-1, 0, 0], [o, o, o, o]); }
}

/** The suites behind the middle stand: glass to the track, stair towers at the
 *  ends, the press box on the roof and the lift core over it all. */
export function buildSuites(quad, groundAt, wall, sign) {
  const A = [281, -1211], Bp = [261, -1296.5];                       // front corners, north then south
  const t = unit([Bp[0] - A[0], Bp[1] - A[1]]), L = Math.hypot(Bp[0] - A[0], Bp[1] - A[1]), into = [t[1], -t[0]].map((v, i, a) => (a[0] < 0 ? v : -v));
  const G = groundAt(A[0] + into[0] * 8, A[1] + into[1] * 8), P = (s, d) => [A[0] + t[0] * s + into[0] * d, A[1] + t[1] * s + into[1] * d];
  const block = (s0, s1, d0, d1, z0, z1, col, style, storey = 3.6, roof = WHITE) => {
    const c = [P(s0, d0), P(s1, d0), P(s1, d1), P(s0, d1)];
    const ar = c.reduce((q, p, i) => q + p[0] * c[(i + 1) % 4][1] - c[(i + 1) % 4][0] * p[1], 0), R = ar > 0 ? c : [...c].reverse();
    for (let i = 0; i < 4; i++) wall(R[i], R[(i + 1) % 4], G + z0, G + z1, col, style, G + z0, storey);
    quad([...R[0], G + z1], [...R[1], G + z1], [...R[2], G + z1], [...R[3], G + z1], roof, [-1, 0, 6]);
  };
  const slab = (s0, s1, d0, d1, z, h = 0.45, col = WHITE) => block(s0, s1, d0, d1, z, z + h, col, 0);
  // Undercroft on columns, then four floors of suites stepping out.
  for (let s = 3; s < L; s += 9) for (const d of [2, 13]) post(quad, P(s, d), G - 1, G + 16, 0.5, into, CONCRETE);
  for (let k = 0; k < 4; k++) {
    const z = 15.6 + k * 3.7, out = -k * 0.9;
    slab(1, L - 1, out - 1.0, 14.6, z);
    block(2, L - 2, out, 14, z + 0.45, z + 3.7, [0.24, 0.27, 0.31], 10, 3.25);
  }
  slab(0, L, -4.6, 15.5, 30.4, 0.7);
  for (const s of [-1, L - 8]) { block(s, s + 9, -0.5, 24, -1, 32.5, [0.66, 0.66, 0.64], 9); slab(s - 0.4, s + 9.4, -0.9, 24.4, 32.5, 0.5, STEEL); }
  block(12, L - 12, 1, 9, 31.1, 35.6, [0.24, 0.27, 0.31], 10, 4.5); slab(11, L - 11, -1.2, 10, 35.6, 0.6);
  block(L / 2 - 6, L / 2 + 6, 9, 21, -1, 41, [0.62, 0.62, 0.61], 9); slab(L / 2 - 6.5, L / 2 + 6.5, 8.5, 21.5, 41, 0.6, STEEL);
  sign?.(P(L / 2, -0.6), t, into, G + 38.9);
  bar(quad, [...P(L / 2, 15), G + 41.5], [...P(L / 2, 15), G + 52], 0.14, WHITE);
}
