// People, for the paddock and the course: a body built from sections along
// its bones, posed by where the hands, knees and head go, with its colours
// laid on by height and side rather than as separate parts. About a thousand
// triangles each. They breathe and shift their weight in the scenery's vertex
// shader (kind 12: `mat.y` is how much a vertex moves, `mat.x` whose turn).
//
// Local frame: u forward, v left, w up, metres, for someone 1.78 m tall.

const SKIN = [[0.80, 0.60, 0.49], [0.72, 0.51, 0.39], [0.56, 0.39, 0.29], [0.38, 0.26, 0.19], [0.84, 0.67, 0.57]];
const HAIR = [[0.07, 0.055, 0.05], [0.17, 0.11, 0.07], [0.30, 0.20, 0.12], [0.45, 0.35, 0.21], [0.10, 0.09, 0.09]];
const LEGS = [[0.13, 0.15, 0.21], [0.36, 0.32, 0.25], [0.10, 0.10, 0.11], [0.24, 0.27, 0.33], [0.30, 0.31, 0.30]];
const SHOE = [[0.09, 0.09, 0.10], [0.72, 0.72, 0.71], [0.13, 0.10, 0.08]];
const shade = (c, k) => [c[0] * k, c[1] * k, c[2] * k];
const mix = (a, b, t) => a.map((v, i) => v + (b[i] - v) * t);
const add = (a, b, k = 1) => [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const len = (a) => Math.hypot(a[0], a[1], a[2]);
const unit = (a) => { const l = len(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

/** Where a two-bone limb's middle joint goes, bent toward `pole`. */
function joint(a, b, l0, l1, pole) {
  const d = sub(b, a), D = Math.min(len(d), (l0 + l1) * 0.995), t = unit(d);
  const x = (D * D + l0 * l0 - l1 * l1) / (2 * D), h = Math.sqrt(Math.max(0, l0 * l0 - x * x));
  const p = unit(sub(pole, t.map((v) => v * (pole[0] * t[0] + pole[1] * t[1] + pole[2] * t[2]))));
  return add(add(a, t, x), p, h);
}

/** Every way to stand. Hands and head in the torso's frame, feet in the world. */
export const POSES = {
  stand: { hands: [[0.07, 0.25, 0.80], [0.05, -0.25, 0.80]], feet: [[0.02, 0.12], [-0.02, -0.12]] },
  folded: { hands: [[0.19, -0.13, 1.18], [0.17, 0.14, 1.12]], feet: [[0.0, 0.14], [0.03, -0.12]], pole: [-0.3, 1, -0.9] },
  hips: { hands: [[0.05, 0.16, 1.00], [0.05, -0.16, 1.00]], feet: [[0.04, 0.17], [-0.04, -0.16]], pole: [-0.5, 1, 0] },
  phone: { hands: [[0.30, 0.05, 1.24], [0.27, -0.06, 1.20]], feet: [[0.0, 0.11], [0.05, -0.11]], look: -0.42 },
  point: { hands: [[0.50, 0.30, 1.42], [0.05, -0.16, 1.00]], feet: [[0.10, 0.12], [-0.08, -0.13]], look: 0.02 },
  radio: { hands: [[0.13, 0.13, 1.50], [0.16, -0.20, 1.06]], feet: [[0.02, 0.14], [0.0, -0.13]], prop: "radio" },
  flag: { hands: [[0.05, 0.25, 0.80], [0.36, -0.40, 1.16]], feet: [[0.05, 0.16], [-0.05, -0.16]] },
  clip: { hands: [[0.30, 0.10, 1.10], [0.30, -0.02, 1.17]], feet: [[0.0, 0.12], [0.04, -0.12]], look: -0.35, prop: "clip" },
  lean: { hands: [[0.52, 0.22, 0.86], [0.52, -0.22, 0.86]], feet: [[-0.06, 0.14], [-0.16, -0.13]], tilt: 0.55, look: 0.05 },
  kneel: { hands: [[0.44, 0.14, 0.62], [0.42, -0.12, 0.70]], feet: [[0.30, 0.13], [-0.42, -0.12]], hip: 0.50, tilt: 0.32, look: -0.1 },
};

/**
 * @param o     the paddock's builder (render/paddock.js `Out`), placed by `at`
 * @param opt   { pose, shirt, vest, helmet, long }
 */
export function person(o, x, y, a, rand, opt = {}) {
  const pick = (l) => l[Math.floor(rand() * l.length)];
  const names = ["stand", "folded", "folded", "hips", "phone", "point", "stand", "radio", "clip"];
  const pose = POSES[opt.pose ?? pick(names)], S = 0.93 + rand() * 0.12, girth = 0.93 + rand() * 0.20, phase = rand() * 60;
  const skin = pick(SKIN), hair = pick(HAIR), legs = pick(LEGS), shoe = pick(SHOE), shirt = opt.shirt ?? shade([0.7, 0.7, 0.7], 0.3 + rand());
  const shorts = opt.vest ? false : rand() < 0.35, longSleeve = opt.long ?? rand() < 0.2, cap = rand() < 0.5, capCol = rand() < 0.5 ? shirt : [0.12, 0.12, 0.14];
  const glasses = rand() < 0.55, tail = !cap && rand() < 0.4, mir = rand() < 0.5 && !opt.pose ? -1 : 1;
  o.at(x, y, a);
  const SEG = 10, hip = pose.hip ?? 0.93, tilt = pose.tilt ?? (rand() - 0.5) * 0.05, ct = Math.cos(tilt), st = Math.sin(tilt);
  const flip = (p) => [p[0], p[1] * mir, p[2]];
  // The torso's frame: leaned about the hips.
  const T = (p) => { const u = p[0], w = p[2] - 0.93; return [u * ct + w * st, p[1], hip + w * ct - u * st]; };
  // On Low they are the same people from two fifths of the triangles.
  const lite = !!o.lite, put = (row, n, seg, col) => o.skin(n, lite ? Math.max(4, Math.round(seg * 0.55)) : seg, (i, k) => row(i, k).map((v) => v * S), col, (p) => [phase, Math.max(0, p[2] / 1.8) ** 1.6, 12]);
  // Sections across a bone path: points, radii across and fore-aft, colours.
  const tube = (P, R, col, seg = 8, side = [0, 1, 0]) => {
    const fr = P.map((p, i) => { const t = unit(sub(P[Math.min(P.length - 1, i + 1)], P[Math.max(0, i - 1)])); const f = unit(cross(side, t)); return [f, cross(t, f)]; });
    put((i, k) => add(add(P[i], fr[i][0], Math.cos(k) * R[i][0]), fr[i][1], Math.sin(k) * R[i][1]), P.length, seg, (i) => (Array.isArray(col[0]) ? col[i] : col));
  };
  const on = (A, B, t) => mix(A, B, t);

  // ---- legs: thigh, knee, calf, cuff; then a shoe with a sole ----
  [1, -1].forEach((s, q) => {
    const f = pose.feet[q], H = [0, s * 0.092, hip - 0.02], down = pose.hip && f[0] < 0;
    const A = [f[0], f[1], down ? 0.10 : 0.095], K = down ? [0.05, f[1], 0.07] : joint(H, A, 0.424, 0.405, [1, 0.05 * s, 0]);
    const g = girth, c = legs, bare = shorts ? skin : c, cu = shorts ? 0.86 : 1;
    tube([on(H, K, -0.08), on(H, K, 0.12), on(H, K, 0.5), on(H, K, 0.86), on(H, K, 0.95), K],
      [[0.098 * g, 0.094 * g], [0.096 * g, 0.092 * g], [0.080 * g, 0.076 * g], [0.068, shorts ? 0.070 : 0.064], [0.060 * cu, 0.057 * cu], [0.060 * cu, 0.056 * cu]], [shade(c, 0.8), c, c, c, bare, bare]);
    tube([on(K, A, -0.03), on(K, A, 0.12), on(K, A, 0.32), on(K, A, 0.68), on(K, A, 0.9), on(K, A, 1.02)],
      shorts ? [[0.052, 0.049], [0.052, 0.048], [0.057, 0.052], [0.040, 0.037], [0.034, 0.032], [0.036, 0.034]] : [[0.062, 0.058], [0.061, 0.057], [0.063, 0.059], [0.055, 0.052], [0.056, 0.053], [0.060, 0.056]],
      shorts ? [skin, skin, skin, skin, [0.8, 0.8, 0.8], [0.8, 0.8, 0.8]] : [c, c, c, c, shade(c, 0.9), shade(c, 0.75)]);
    const yaw = s * 0.16, cy = Math.cos(yaw), sy = Math.sin(yaw), sole = mix(shoe, [0.8, 0.8, 0.8], 0.5);
    const R = [[-0.075, 0.028, 0.055], [-0.06, 0.036, 0.085], [0.0, 0.040, 0.095], [0.06, 0.044, 0.070], [0.13, 0.048, 0.050], [0.175, 0.040, 0.040], [0.195, 0.018, 0.026]];
    put((i, k) => { const cu2 = Math.cos(k) * R[i][1], sw = Math.sin(k), w = sw < 0 ? 0.004 : R[i][2] * sw ** 0.7; return [A[0] + R[i][0] * cy - cu2 * sy, A[1] + R[i][0] * sy + cu2 * cy, w + (down ? 0.03 : 0)]; }, R.length, 10, (i, k) => (k > 5 ? sole : shoe));
  });

  // ---- trunk: a squared-off oval, hem to collar ----
  const vest = opt.vest, belt = [0.08, 0.07, 0.07], tuck = rand() < 0.5;
  const B = [[0.875, 0.088, 0.135, 0], [0.922, 0.106, 0.155, 0], [0.93, 0.108, 0.158, 0], [0.985, 0.110, 0.160, 0], [1.00, 0.112, 0.161, 0], [1.012, 0.111, 0.160, 0],
    // Doubled rows: a colour changes across them, not over a hand's breadth.
    [1.078, 0.104, 0.149, 0.003], [1.080, 0.104, 0.149, 0.004], [1.118, 0.104, 0.149, 0.004], [1.120, 0.104, 0.150, 0.005], [1.20, 0.110, 0.158, 0.008], [1.31, 0.120, 0.178, 0.010], [1.385, 0.110, 0.190, 0.002], [1.435, 0.088, 0.165, -0.008], [1.468, 0.066, 0.105, -0.012], [1.492, 0.056, 0.066, -0.010]];
  const hem = tuck ? 1.0 : 0.93, gT = (w) => (w < 1.25 ? girth : 1 + (girth - 1) * 0.5);
  put((i, k) => {
    const [w, ru, rv, du] = B[i], c = Math.cos(k), s = Math.sin(k), e = 0.82, out = !tuck && w > 0.9 && w < 1.02 ? 1.05 : 1;
    return T([du + Math.sign(c) * Math.abs(c) ** e * ru * gT(w) * out, Math.sign(s) * Math.abs(s) ** e * rv * gT(w) * out, w]);
  }, B.length, 14, (i, k) => {
    const w = B[i][0], v = Math.abs(Math.sin(k)), front = Math.cos(k) > 0;
    if (w < hem) return legs; if (tuck && w <= 1.0) return belt;
    if (vest) { if ((w > 1.079 && w < 1.119) || (v > 0.45 && v < 0.75 && w > 1.09 && w < 1.44)) return [0.80, 0.82, 0.78]; return vest; }
    if (w > 1.46) return shade(shirt, 0.72);
    return front && v < 0.12 && w > 1.3 ? shade(shirt, 0.86) : shade(shirt, 0.94 + 0.08 * (w - 1));
  });

  // ---- arms: shoulder, sleeve, forearm, and a hand with a thumb ----
  const hands = [];
  [1, -1].forEach((s, q) => {
    const Sh = T([-0.005, s * 0.188, 1.405]), W = T(mir > 0 ? pose.hands[q] : flip(pose.hands[1 - q]));
    const pole = pose.pole ? [pose.pole[0], pose.pole[1] * s, pose.pole[2]] : [-0.75, 0.45 * s, -0.5];
    const E = joint(Sh, W, 0.285, 0.265, pole), sl = vest && !longSleeve ? shade(shirt, 0.9) : shirt, fore = longSleeve ? sl : skin;
    tube([add(Sh, unit(sub(E, Sh)), -0.045), on(Sh, E, 0.02), on(Sh, E, 0.28), on(Sh, E, 0.58), on(Sh, E, 0.62), E],
      [[0.026, 0.028], [0.052, 0.056], [0.052, 0.054], [longSleeve ? 0.050 : 0.058, longSleeve ? 0.050 : 0.058], [0.043, 0.043], [0.040, 0.040]], [sl, sl, sl, shade(sl, 0.9), fore, fore]);
    const Wr = on(E, W, 0.98);
    tube([on(E, W, -0.05), on(E, W, 0.22), on(E, W, 0.7), Wr], longSleeve ? [[0.043, 0.043], [0.046, 0.046], [0.038, 0.038], [0.036, 0.036]] : [[0.038, 0.038], [0.042, 0.040], [0.031, 0.029], [0.026, 0.024]], fore);
    const d = unit(sub(W, E));
    tube([Wr, add(Wr, d, 0.035), add(Wr, d, 0.085), add(Wr, d, 0.125), add(Wr, d, 0.148)], [[0.024, 0.020], [0.035, 0.019], [0.037, 0.016], [0.029, 0.013], [0.010, 0.007]], skin, 7);
    const th = unit(cross(d, [0, s, 0]));
    if (!lite) tube([add(Wr, d, 0.03), add(add(Wr, d, 0.075), th, 0.05), add(add(Wr, d, 0.105), th, 0.055)], [[0.014, 0.014], [0.012, 0.012], [0.007, 0.007]], skin, 5);
    hands.push(add(Wr, d, 0.07));
  });

  // ---- neck and head ----
  const N = T([-0.012, 0, 1.49]), nod = pose.look ?? (rand() - 0.6) * 0.18, turn = (rand() - 0.5) * 0.9, cn = Math.cos(nod), sn = Math.sin(nod), cu = Math.cos(turn), su = Math.sin(turn);
  tube([T([-0.018, 0, 1.44]), T([-0.008, 0, 1.50]), T([0.004, 0, 1.56])], [[0.056, 0.058], [0.050, 0.052], [0.050, 0.050]], skin, 9);
  // Head frame: origin at the top of the neck; f forward, w up.
  const Hd = (f, v, w) => { const f1 = f * cn - w * sn, w1 = f * sn + w * cn; return [N[0] + 0.018 + f1 * cu - v * su, N[1] + f1 * su + v * cu, N[2] + 0.03 + w1]; };
  // [height, front, back, half width]
  const H = [[0.015, 0.040, 0.045, 0.036], [0.030, 0.078, 0.052, 0.046], [0.055, 0.088, 0.066, 0.056], [0.085, 0.089, 0.083, 0.064], [0.120, 0.088, 0.096, 0.071], [0.150, 0.091, 0.101, 0.074], [0.180, 0.087, 0.100, 0.073], [0.210, 0.070, 0.086, 0.063], [0.232, 0.042, 0.056, 0.042], [0.242, 0.006, 0.010, 0.008]];
  const bald = !cap && !tail && rand() < 0.06, lineF = 0.172;
  put((i, k) => { const [w, f, b, v] = H[i], c = Math.cos(k); return Hd(c > 0 ? c * f : c * b, Math.sin(k) * v, w); }, H.length, 14, (i, k) => {
    const w = H[i][0], c = Math.cos(k);
    if (!bald && (w > lineF || (c < -0.05 && w > 0.075) || (c < 0.25 && w > 0.13))) return hair;
    if (c > 0.6 && w > 0.045 && w < 0.06) return mix(skin, [0.55, 0.22, 0.20], 0.35);                    // mouth
    if (!glasses && c > 0.6 && c < 0.97 && w > 0.11 && w < 0.13) return mix(skin, [0.1, 0.08, 0.07], 0.5); // eyes
    return shade(skin, 0.92 + 0.5 * (w - 0.05));
  });
  const nose = [[0.128, 0.086, 0.006, 0.006], [0.098, 0.104, 0.011, 0.010], [0.080, 0.106, 0.014, 0.010], [0.072, 0.088, 0.010, 0.006]];
  if (!lite) put((i, k) => { const [w, f, v, d] = nose[i]; return Hd(f + Math.cos(k) * d, Math.sin(k) * v, w); }, 4, 6, () => skin);
  if (!lite) for (const s of [1, -1]) put((i, k) => { const r = [0.004, 0.020, 0.018, 0.004][i]; return Hd(-0.006 + Math.cos(k) * r * 0.8, s * (0.068 + i * 0.006), 0.112 + Math.sin(k) * r * 1.35); }, 4, 7, () => shade(skin, 0.9));
  if (glasses) put((i, k) => { const w = [0.112, 0.116, 0.134, 0.138][i], g = [0.0, 0.008, 0.009, 0.0][i]; const q = (k / 6.2832) * 2.7 - 1.35; return Hd(Math.cos(q) * (0.088 + g), Math.sin(q) * (0.072 + g), w); }, 4, 12, () => [0.035, 0.035, 0.045]);
  if (cap) {
    const C = [[0.158, 1.07], [0.185, 1.08], [0.212, 1.06], [0.236, 0.80], [0.250, 0.10]];
    put((i, k) => { const c = Math.cos(k), g = C[i][1]; return Hd((c > 0 ? c * 0.092 : c * 0.103) * g, Math.sin(k) * 0.076 * g, C[i][0]); }, 5, 12, () => capCol);
    put((i, k) => { const t = Math.cos(k), r = i === 1 ? 1 : i === 0 || i === 2 ? 0.98 : 0.2; return Hd(0.080 + Math.max(0, Math.sin(k)) * 0.082 * r, t * 0.066 * r, 0.166 - 0.012 * Math.max(0, Math.sin(k)) + [0.005, 0, -0.005, -0.002][i]); }, 4, 14, () => shade(capCol, 0.85));
  } else if (tail) {
    tube([Hd(-0.095, 0, 0.17), Hd(-0.135, 0, 0.14), Hd(-0.140, 0, 0.06), Hd(-0.120, 0, -0.03)], [[0.018, 0.020], [0.028, 0.030], [0.024, 0.026], [0.006, 0.008]], hair, 7);
  }

  // ---- what they hold ----
  const box = (c, r, col) => o.box((c[0] - r[0]) * S, (c[1] - r[1]) * S, (c[2] - r[2]) * S, (c[0] + r[0]) * S, (c[1] + r[1]) * S, (c[2] + r[2]) * S, col);
  if (pose === POSES.phone) box(add(on(hands[0], hands[1], 0.5), [0.02, 0, 0.03]), [0.012, 0.04, 0.07], [0.05, 0.05, 0.06]);
  if (pose.prop === "radio") { const h = hands[mir > 0 ? 0 : 1]; box(add(h, [0.03, 0, 0.02]), [0.018, 0.028, 0.06], [0.06, 0.06, 0.06]); }
  if (pose.prop === "clip") box(add(on(hands[0], hands[1], 0.5), [0.03, 0, 0.02]), [0.10, 0.11, 0.008], [0.86, 0.86, 0.84]);
  return { S, hands };
}
