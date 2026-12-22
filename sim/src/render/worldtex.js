// The world's textures, made at load rather than shipped.
//
// The ground, the clouds and the leaves used to be value noise evaluated per
// pixel, per frame: up to twenty lattice lookups on a ground fragment and
// twelve more for the clouds in every reflection AND in every fogged pixel.
// Baking the same kind of thing ONCE into mipmapped textures is cheaper every
// frame, and buys detail no per-pixel budget would: real aggregate with a
// normal map, cracks, ray-marched cumulus.
//
//   asphalt  R tone  G,B normal xz  A cavity      tiles, 1.7 m
//   macro    R wear  G cracks       B stains  A broad tone   tiles, 46 m
//   grass    R tone  G dryness      B,A normal xz tiles, 2.6 m
//   clouds   R sunlit  G ambient  A coverage, premultiplied; the upper
//            hemisphere, paraboloid-mapped (uv = d.xz / (1 + d.y))
//   foliage  R shade, A coverage: the atlas in FOLIAGE_UV
//
// The tiles hold their mean in the last mip, and the shaders divide by it, so
// a surface's albedo is the authored one whatever the bake's average is.
//
// The clouds are the only heavy bake, so they are done a tile at a time over
// many frames (`stepClouds`): a slow GPU never sees one long draw, which on
// Windows is what gets a context reset.

const QUAD_VS = `#version 300 es
out vec2 vUv;
void main() {
  vec2 p = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
  vUv = p * 0.5 + 0.5;
  gl_Position = vec4(p, 0.0, 1.0);
}`;

const NOISE_GLSL = `
precision highp float;
precision highp int;
uvec2 pcg(uvec2 v) {
  v = v * 1664525u + 1013904223u;
  v.x += v.y * 1664525u; v.y += v.x * 1664525u; v ^= v >> 16u;
  v.x += v.y * 1664525u; v.y += v.x * 1664525u; v ^= v >> 16u;
  return v;
}
vec2 h2(ivec2 c, int per, int seed) {
  c = ((c % per) + per) % per;
  return vec2(pcg(uvec2(c + ivec2(seed * 131, seed * 71)))) * (1.0 / 4294967296.0);
}
// Value noise and fbm that tile over uv 0..1; \`per\` is cells across the tile.
float vn(vec2 uv, int per, int seed) {
  vec2 p = uv * float(per), f = fract(p); ivec2 i = ivec2(floor(p));
  f = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
  return mix(mix(h2(i, per, seed).x, h2(i + ivec2(1, 0), per, seed).x, f.x),
             mix(h2(i + ivec2(0, 1), per, seed).x, h2(i + ivec2(1, 1), per, seed).x, f.x), f.y);
}
float fb(vec2 uv, int per, int oct, int seed) {
  float s = 0.0, a = 0.5, n = 0.0;
  for (int k = 0; k < oct; k++) { s += a * vn(uv, per, seed + k); n += a; a *= 0.5; per *= 2; }
  return s / n;
}
// Tiling Worley: nearest distance, second nearest, and the nearest cell's hash.
vec3 worley(vec2 uv, int per, int seed) {
  vec2 p = uv * float(per), f = fract(p); ivec2 i = ivec2(floor(p));
  float d1 = 9.0, d2 = 9.0, id = 0.0;
  for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++) {
    vec2 r = h2(i + ivec2(x, y), per, seed);
    float d = length(vec2(x, y) + 0.1 + 0.8 * r - f);
    if (d < d1) { d2 = d1; d1 = d; id = fract(r.x * 17.31 + r.y * 7.77); } else if (d < d2) d2 = d;
  }
  return vec3(d1, d2, id);
}`;

const ASPHALT_FS = `#version 300 es
${NOISE_GLSL}
in vec2 vUv;
out vec4 frag;
// Stones pressed into binder: two sizes, each a flat-topped bump.
vec2 surf(vec2 uv) {
  vec3 a = worley(uv, 96, 3), b = worley(uv + 0.37, 190, 9);
  float ha = smoothstep(0.62, 0.22, a.x) * step(0.25, a.z);
  float hb = smoothstep(0.60, 0.20, b.x) * 0.55;
  float h = max(ha, hb);
  float id = ha > hb ? a.z : b.z;
  float grit = vn(uv, 512, 21);
  // Most stones are close to the binder's grey; a few are pale quartz or dark.
  float tone = 0.40 + h * (0.10 + 0.34 * (id - 0.45)) + (id > 0.955 ? 0.22 * h : 0.0) + (grit - 0.5) * 0.16;
  return vec2(h + grit * 0.18, tone);
}
void main() {
  float e = 1.0 / 1024.0;
  vec2 s = surf(vUv);
  float hx = surf(vUv + vec2(e, 0.0)).x, hy = surf(vUv + vec2(0.0, e)).x;
  vec2 n = clamp(vec2(s.x - hx, s.x - hy) * 0.9, -1.0, 1.0);
  frag = vec4(s.y, n * 0.5 + 0.5, s.x / 1.2);
}`;

const MACRO_FS = `#version 300 es
${NOISE_GLSL}
in vec2 vUv;
out vec4 frag;
void main() {
  vec2 w = vec2(fb(vUv, 8, 5, 40), fb(vUv, 8, 5, 50)) - 0.5;
  float wear = fb(vUv + w * 0.10, 6, 7, 1);
  // Cracks: cell borders of a warped Worley, broken up so they come and go.
  vec2 cu = vUv + w * 0.09 + (vec2(fb(vUv, 48, 4, 60), fb(vUv, 48, 4, 70)) - 0.5) * 0.014;
  vec3 c = worley(cu, 6, 5), c2 = worley(cu + 0.21, 17, 6);
  float run = smoothstep(0.48, 0.62, fb(vUv, 5, 3, 80));
  float run2 = smoothstep(0.58, 0.70, fb(vUv, 7, 3, 90));
  float crack = (1.0 - smoothstep(0.004, 0.020, c.y - c.x)) * run
              + (1.0 - smoothstep(0.010, 0.050, c2.y - c2.x)) * run2 * 0.6;
  // Stains: soft dark spots, some with a drip trail of small ones.
  vec3 s = worley(vUv + w * 0.02, 22, 12);
  float stain = smoothstep(0.34, 0.05, s.x * (0.8 + 0.9 * vn(vUv, 90, 13))) * step(0.80, s.z);
  stain = max(stain, smoothstep(0.62, 0.80, fb(vUv + w * 0.2, 9, 5, 100)) * 0.55);
  frag = vec4(wear, clamp(crack, 0.0, 1.0), stain, fb(vUv + w * 0.2, 3, 6, 120));
}`;

const GRASS_FS = `#version 300 es
${NOISE_GLSL}
in vec2 vUv;
out vec4 frag;
// Short strokes at random headings, in layers; the top ones catch the light.
vec2 blades(vec2 uv, int per, int seed) {
  vec2 p = uv * float(per), f = fract(p); ivec2 i = ivec2(floor(p));
  float best = 0.0, id = 0.0;
  for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++) {
    vec2 r = h2(i + ivec2(x, y), per, seed), r2 = h2(i + ivec2(x, y), per, seed + 7);
    vec2 d = f - vec2(x, y) - r;
    float a = r2.x * 6.2832, ca = cos(a), sa = sin(a);
    vec2 q = vec2(ca * d.x + sa * d.y, -sa * d.x + ca * d.y);
    q.y += q.x * q.x * (r2.y - 0.5) * 0.9;
    float m = smoothstep(0.95, 0.55, abs(q.x)) * smoothstep(0.13, 0.03, abs(q.y)) * (0.45 + 0.55 * r2.y) * (0.75 + 0.35 * q.x);
    if (m > best) { best = m; id = r.y; }
  }
  return vec2(best, id);
}
float hgt(vec2 uv, out float dry) {
  vec2 a = blades(uv, 26, 1), b = blades(uv + 0.31, 40, 2), c = blades(uv + 0.67, 58, 3);
  float h = max(a.x, max(b.x * 0.8, c.x * 0.62));
  dry = a.x >= h ? a.y : b.y;
  return h;
}
void main() {
  float dry, t; float e = 1.5 / 1024.0;
  float h = hgt(vUv, dry);
  float hx = hgt(vUv + vec2(e, 0.0), t), hy = hgt(vUv + vec2(0.0, e), t);
  float clump = fb(vUv, 6, 5, 30);
  vec2 n = clamp(vec2(h - hx, h - hy) * 0.8, -1.0, 1.0);
  frag = vec4(clamp(0.16 + 0.62 * h + 0.36 * (clump - 0.5), 0.0, 1.0),
              clamp(0.45 + 0.5 * (dry - 0.5) + 0.9 * (fb(vUv, 4, 4, 44) - 0.5), 0.0, 1.0), n * 0.5 + 0.5);
}`;

// Fair-weather cumulus, marched through a curved layer from the ground.
const CLOUD_FS = `#version 300 es
${NOISE_GLSL}
in vec2 vUv;
uniform vec3 uSunDir;
out vec4 frag;
float h3(ivec3 c) { return float(pcg(uvec2(c.x + c.z * 1619, c.y + c.z * 31337)).x) * (1.0 / 4294967296.0); }
float n3(vec3 p) {
  ivec3 i = ivec3(floor(p)); vec3 f = fract(p); f = f * f * (3.0 - 2.0 * f);
  return mix(mix(mix(h3(i), h3(i + ivec3(1,0,0)), f.x), mix(h3(i + ivec3(0,1,0)), h3(i + ivec3(1,1,0)), f.x), f.y),
             mix(mix(h3(i + ivec3(0,0,1)), h3(i + ivec3(1,0,1)), f.x), mix(h3(i + ivec3(0,1,1)), h3(i + ivec3(1,1,1)), f.x), f.y), f.z);
}
const float RE = 6360.0, H0 = 1.25, H1 = 2.75;   // km
float alt(vec3 p) { return length(p + vec3(0.0, RE, 0.0)) - RE; }
// Noise folded about its middle: round lobes meeting in creases, which is what
// a cumulus is made of and plain noise is not.
float bil(vec3 p) { return 1.0 - abs(n3(p) * 2.0 - 1.0); }
float dens(vec3 p, bool fine) {
  float h = (alt(p) - H0) / (H1 - H0);
  if (h < 0.0 || h > 1.0) return 0.0;
  // Where a cloud is, and how tall it grows there.
  vec3 q = vec3(p.x, 0.0, p.z);
  // The field is bent by a finer one, so no outline is a plain oval.
  q += (vec3(n3(q * 1.7 + 61.0), 0.0, n3(q * 1.7 + 87.0)) - vec3(0.5, 0.0, 0.5)) * 0.85;
  float cov = n3(q * 0.40 + 11.0) * 0.56 + n3(q * 1.05 + 5.0) * 0.44;
  cov = smoothstep(0.565, 0.80, cov);
  if (cov <= 0.0) return 0.0;
  // Flat base, sides that stand up, a top that rolls over: not a cone.
  float top = 0.30 + 0.62 * n3(q * 0.75 + 31.0);
  float d = min(1.0, cov * 2.2) * smoothstep(0.0, 0.13, h - 0.07 * n3(p * 1.9 + 43.0)) - smoothstep(top * 0.35, top * 1.15, h) * (1.25 - 0.35 * cov);
  if (d <= 0.12) return 0.0;
  float b = (1.0 - bil(p * 2.1)) * 0.46 + (1.0 - bil(p * 4.7 + 3.1)) * 0.30;
  if (fine) b += (1.0 - bil(p * 10.3 + 7.7)) * 0.21 + (1.0 - bil(p * 23.0)) * 0.13; else b += 0.15;
  return clamp((d - b * (0.66 + 0.55 * h)) * 2.5, 0.0, 1.0);
}
float hit(vec3 d, float h) { float b = RE * d.y; return -b + sqrt(b * b + 2.0 * RE * h + h * h); }
void main() {
  vec2 q = vUv * 2.0 - 1.0;
  float r2 = dot(q, q);
  if (r2 > 1.02) { frag = vec4(0.0); return; }
  vec3 d = normalize(vec3(2.0 * q.x, max(1.0 - r2, 0.0), 2.0 * q.y));
  float t0 = hit(d, H0), t1 = min(hit(d, H1), t0 + 9.0);
  const int N = 72;
  float dt = (t1 - t0) / float(N);
  float t = t0 + dt * (0.25 + 0.5 * h2(ivec2(gl_FragCoord.xy), 4096, 5).x);
  float T = 1.0, sunE = 0.0, ambE = 0.0;
  float mu = dot(d, uSunDir);
  // Forward lobe for the silver lining, a broad one for everything else.
  float ph = 0.72 + 0.9 * pow(max(mu, 0.0), 8.0);
  for (int i = 0; i < N && T > 0.02; i++, t += dt) {
    vec3 p = d * t;
    float s = dens(p, true);
    if (s <= 0.0) continue;
    float od = 0.0;
    for (int k = 0; k < 5; k++) od += dens(p + uSunDir * (0.05 + 0.11 * float(k)), false) * 0.11;
    float h = clamp((alt(p) - H0) / (H1 - H0), 0.0, 1.0);
    // Beer, plus a slower term standing in for multiple scattering.
    float lit = max(exp(-od * 9.0), 0.55 * exp(-od * 2.0));
    float a = 1.0 - exp(-s * dt * 12.0);
    sunE += T * a * lit * ph;
    ambE += T * a * (0.62 + 0.40 * smoothstep(0.0, 0.45, h));
    T *= 1.0 - a;
  }
  float A = 1.0 - T;
  // A little cirrus high above, only where it is clear.
  vec2 cp = d.xz / (d.y + 0.12);
  mat2 R = mat2(0.83, 0.56, -0.56, 0.83);
  vec2 cq = R * cp;
  float ci = n3(vec3(cq.x * 0.7, cq.y * 3.2, 1.0) + n3(vec3(cq * 1.7, 4.0)) * 1.4) * 0.6 + n3(vec3(cq.x * 2.3, cq.y * 11.0, 9.0)) * 0.4;
  ci = smoothstep(0.50, 0.95, ci) * smoothstep(0.42, 0.65, n3(vec3(cp * 0.55, 20.0))) * 0.34 * T;
  sunE += ci * 0.62; ambE += ci * 0.8; A += ci * 0.8;
  // Far cloud dissolves into the haze it is seen through.
  float haze = exp(-t0 / 34.0);
  frag = vec4(sunE * 0.60, ambE, 0.0, min(A, 1.0)) * haze;
}`;

function compile(gl, vs, fs) {
  const p = gl.createProgram();
  for (const [type, src] of [[gl.VERTEX_SHADER, vs], [gl.FRAGMENT_SHADER, fs]]) {
    const s = gl.createShader(type);
    gl.shaderSource(s, src); gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(`world texture shader: ${gl.getShaderInfoLog(s)}`);
    gl.attachShader(p, s); gl.deleteShader(s);
  }
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(`world texture link: ${gl.getProgramInfoLog(p)}`);
  return p;
}

function target(gl, size, wrap, aniso) {
  const tex = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, tex);
  gl.texStorage2D(gl.TEXTURE_2D, Math.floor(Math.log2(size)) + 1, gl.RGBA8, size, size);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, wrap);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, wrap);
  setAniso(gl, aniso);
  return tex;
}
function setAniso(gl, n) {
  const ext = gl.getExtension("EXT_texture_filter_anisotropic");
  if (ext) gl.texParameterf(gl.TEXTURE_2D, ext.TEXTURE_MAX_ANISOTROPY_EXT, Math.min(n, gl.getParameter(ext.MAX_TEXTURE_MAX_ANISOTROPY_EXT) || 1));
}

/** Where things are in the foliage atlas: [u0, v0, u1, v1], v down the image. */
const AT = 1024;
const cell = (x, y, w, h) => [x / AT, y / AT, (x + w) / AT, (y + h) / AT];
export const FOLIAGE_UV = {
  leaves: cell(4, 4, 376, 376), bough: cell(388, 4, 376, 376), tuft: cell(772, 4, 248, 376),
  broad: cell(4, 388, 376, 376), pine: cell(388, 388, 376, 376), poplar: cell(772, 388, 248, 376),
  line: [0, 770 / AT, 1, 1022 / AT],
};

/** The leaf atlas, painted once on a 2D canvas: shade in R, coverage in A. */
function paintFoliage() {
  let s = 90210;
  const rnd = () => ((s = (s * 16807) % 2147483647) / 2147483647);
  const c = Object.assign(document.createElement("canvas"), { width: AT, height: AT });
  const g = c.getContext("2d", { willReadFrequently: true });
  const leaf = (x, y, len, wid, a, v) => {
    g.save(); g.translate(x, y); g.rotate(a);
    const k = Math.max(0, Math.min(255, Math.round(v)));
    g.fillStyle = `rgb(${k},${k},${k})`;
    g.beginPath(); g.moveTo(-len / 2, 0); g.quadraticCurveTo(0, -wid, len / 2, 0); g.quadraticCurveTo(0, wid, -len / 2, 0); g.fill();
    g.restore();
  };
  const clip = (x, y, w, h, fn) => { g.save(); g.beginPath(); g.rect(x, y, w, h); g.clip(); g.translate(x, y); fn(w, h); g.restore(); };
  // A spray of leaves: dark ones first, light ones on top, ragged at the rim.
  clip(4, 4, 376, 376, (w, h) => {
    for (let i = 0; i < 620; i++) {
      const a = rnd() * 6.283, lobe = 0.80 + 0.20 * Math.sin(a * 5 + 1) * Math.sin(a * 3), r = Math.sqrt(rnd()) * 168 * lobe;
      const lit = i / 620;
      leaf(w / 2 + Math.cos(a) * r, h / 2 + Math.sin(a) * r, 24 + rnd() * 16, 9 + rnd() * 5, rnd() * 6.283, 70 + lit * 125 + rnd() * 50);
    }
  });
  // A conifer bough: twigs off a drooping spine, needles off the twigs.
  clip(388, 4, 376, 376, (w, h) => {
    for (let pass = 0; pass < 2; pass++) for (let k = 0; k < 34; k++) {
      const t = k / 34, x0 = 14 + t * 330, y0 = h * 0.40 + t * t * 70, L = (1 - t * 0.8) * 125 + 14;
      for (const sd of [-1, 1]) {
        const ang = sd * (0.95 - 0.25 * t) + (rnd() - 0.5) * 0.25;
        for (let q = 0; q < 26; q++) {
          const f = q / 26 * L, x = x0 + Math.cos(ang) * f, y = y0 + Math.sin(ang) * f + f * f * 0.0012;
          leaf(x, y, 20 + rnd() * 9, 2.6, ang + (rnd() - 0.5) * 1.7, 62 + pass * 60 + rnd() * 75);
        }
      }
    }
  });
  // A tuft of long grass.
  clip(772, 4, 248, 376, (w, h) => {
    for (let i = 0; i < 95; i++) {
      const x = w * (0.14 + 0.72 * rnd()), hgt = h * (0.35 + 0.6 * rnd()), lean = (rnd() - 0.5) * 95, v = 95 + rnd() * 130;
      const k = Math.round(v); g.fillStyle = `rgb(${k},${k},${k})`;
      g.beginPath(); g.moveTo(x - 3.2, h); g.quadraticCurveTo(x, h - hgt * 0.6, x + lean, h - hgt); g.quadraticCurveTo(x + 4, h - hgt * 0.5, x + 3.2, h); g.fill();
    }
  });
  // Whole trees, for the far woods. Clumps from the back to the front, each
  // lit from above.
  const crown = (w, h, cx, y0, y1, rx, n, seedR) => {
    const clumps = [];
    for (let i = 0; i < n; i++) {
      const t = rnd(), a = Math.sqrt(rnd()) * (rnd() < 0.5 ? -1 : 1);
      const y = y0 + (y1 - y0) * t, env = Math.sqrt(Math.max(0, 1 - Math.pow(t * 2 - 1.05, 2))) * 0.9 + 0.12;
      clumps.push([cx + a * rx * env, y, seedR * (0.7 + 0.6 * rnd())]);
    }
    clumps.sort((p, q) => q[1] - p[1]);
    for (const [x, y, r] of clumps) for (let k = 0; k < 40; k++) {
      const a = rnd() * 6.283, rr = Math.sqrt(rnd()) * r, up = -Math.sin(a) * rr / r;
      leaf(x + Math.cos(a) * rr, y + Math.sin(a) * rr * 0.85, 9 + rnd() * 7, 4 + rnd() * 2, rnd() * 6.283,
        78 + 62 * up + 70 * (1 - (y - y0) / (y1 - y0)) + rnd() * 48);
    }
  };
  const stem = (x, y0, y1, w0) => { g.fillStyle = "rgb(58,58,58)"; g.fillRect(x - w0 / 2, y0, w0, y1 - y0); };
  clip(4, 388, 376, 376, (w, h) => { stem(w / 2, h * 0.6, h, 13); crown(w, h, w / 2, 40, h * 0.80, w * 0.40, 60, 36); });
  clip(772, 388, 248, 376, (w, h) => { stem(w / 2, h * 0.6, h, 10); crown(w, h, w / 2, 34, h * 0.86, w * 0.33, 52, 28); });
  const pine = (cx, top, base, half) => {
    for (let k = 0; k < 30; k++) {
      const t = k / 30, y = top + (base - top) * t, half2 = half * (0.05 + 0.95 * t) * (0.8 + 0.3 * rnd());
      for (let i = 0; i < 26 + 50 * t; i++) {
        const u = (rnd() * 2 - 1), x = cx + u * half2;
        leaf(x, y + Math.abs(u) * half2 * 0.35 + rnd() * 8, 15 + rnd() * 9, 3, (u < 0 ? 2.6 : 0.5) + (rnd() - 0.5) * 0.7, 62 + 70 * rnd() + 40 * (1 - Math.abs(u)));
      }
    }
  };
  clip(388, 388, 376, 376, (w, h) => { stem(w / 2, h * 0.8, h, 10); pine(w / 2, 12, h * 0.90, w * 0.30); });
  // A treeline that wraps across the atlas: draw everything near an edge twice.
  clip(0, 770, 1024, 252, (w, h) => {
    g.fillStyle = "rgb(70,70,70)"; g.fillRect(0, h * 0.62, w, h);
    for (let i = 0; i < 74; i++) {
      const x = ((i * 0.618034) % 1) * w, top = h * (0.10 + 0.38 * rnd()), pineish = rnd() < 0.25, keep = s;
      for (const ox of [-w, 0, w]) {
        if (x + ox < -90 || x + ox > w + 90) continue;
        s = keep;
        if (pineish) pine(x + ox, top, h, 34); else crown(w, h, x + ox, top + 18, h * 1.02, 44, 16, 24);
      }
    }
  });
  const im = g.getImageData(0, 0, AT, AT), d = im.data;
  // The canvas stores premultiplied, so clear texels come back black and would
  // draw a dark rim round every leaf once filtered. Give them the mean shade.
  for (let i = 0; i < d.length; i += 4) if (d[i + 3] < 24) { d[i] = d[i + 1] = d[i + 2] = 118; }
  return im;
}

export class WorldTextures {
  constructor(gl, sun) {
    this.gl = gl;
    this.sun = sun;
    this.aniso = 8;
    const t0 = performance.now();
    this.vao = gl.createVertexArray();
    this.fbo = gl.createFramebuffer();
    this.asphalt = this._bake(ASPHALT_FS, 1024);
    this.macro = this._bake(MACRO_FS, 1024);
    this.grass = this._bake(GRASS_FS, 1024);
    const im = paintFoliage();
    this.foliage = target(gl, AT, gl.CLAMP_TO_EDGE, 4);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.REPEAT);   // the treeline runs round the horizon
    gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, false);
    gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, false);
    gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, AT, AT, gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array(im.data.buffer));
    gl.generateMipmap(gl.TEXTURE_2D);
    gl.bindTexture(gl.TEXTURE_2D, null);
    this.clouds = null;
    this._job = null;
    const am = this._mean(this.asphalt), mm = this._mean(this.macro), gm = this._mean(this.grass);
    this.tileMean = new Float32Array([am[0], mm[0], gm[0], gm[1]]);
    this.bakeMs = Math.round(performance.now() - t0);
  }

  _run(prog, tex, x, y, w, h, size) {
    const gl = this.gl;
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.fbo);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, tex, 0);
    gl.viewport(0, 0, size, size);
    gl.enable(gl.SCISSOR_TEST); gl.scissor(x, y, w, h);
    gl.disable(gl.DEPTH_TEST); gl.disable(gl.BLEND); gl.disable(gl.CULL_FACE);
    gl.useProgram(prog);
    gl.bindVertexArray(this.vao);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
    gl.bindVertexArray(null);
    gl.disable(gl.SCISSOR_TEST); gl.enable(gl.DEPTH_TEST);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  }

  /** A tile's average: its 1x1 mip, read back once at load so that no shader
   *  has to fetch a constant for every pixel it draws. */
  _mean(tex) {
    const gl = this.gl, fbo = gl.createFramebuffer(), px = new Uint8Array(4);
    const was = gl.getParameter(gl.FRAMEBUFFER_BINDING);
    gl.bindFramebuffer(gl.FRAMEBUFFER, fbo);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, tex, 10);
    gl.readPixels(0, 0, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, px);
    gl.bindFramebuffer(gl.FRAMEBUFFER, was);
    gl.deleteFramebuffer(fbo);
    return [...px].map((v) => Math.max(v, 1) / 255);
  }

  _bake(fs, size) {
    const gl = this.gl;
    const prog = compile(gl, QUAD_VS, fs);
    const tex = target(gl, size, gl.REPEAT, this.aniso);
    this._run(prog, tex, 0, 0, size, size, size);
    gl.bindTexture(gl.TEXTURE_2D, tex);
    gl.generateMipmap(gl.TEXTURE_2D);
    gl.bindTexture(gl.TEXTURE_2D, null);
    gl.deleteProgram(prog);
    return tex;
  }

  /** The graphics preset: cloud map size and anisotropy. */
  configure({ cloudSize, aniso }) {
    const gl = this.gl;
    if (aniso !== this.aniso) {
      this.aniso = aniso;
      for (const t of [this.asphalt, this.macro, this.grass]) { gl.bindTexture(gl.TEXTURE_2D, t); setAniso(gl, aniso); }
      gl.bindTexture(gl.TEXTURE_2D, null);
    }
    if (this.cloudSize === cloudSize) return;
    this.cloudSize = cloudSize;
    if (this._job) { gl.deleteTexture(this._job.tex); gl.deleteProgram(this._job.prog); }
    const tex = target(gl, cloudSize, gl.CLAMP_TO_EDGE, 1);
    const prog = compile(gl, QUAD_VS, CLOUD_FS);
    gl.useProgram(prog);
    gl.uniform3f(gl.getUniformLocation(prog, "uSunDir"), this.sun[0], this.sun[1], this.sun[2]);
    this._job = { tex, prog, size: cloudSize, next: 0 };
    // Until the first bake lands the sky is simply clear.
    if (!this.clouds) {
      this.clouds = target(gl, 1, gl.CLAMP_TO_EDGE, 1);
      gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array(4));
    }
    gl.bindTexture(gl.TEXTURE_2D, null);
  }

  /** Bake one 128 px tile of the cloud map. Returns true while there is more. */
  stepClouds() {
    const j = this._job;
    if (!j) return false;
    const gl = this.gl, T = 128, n = j.size / T;
    const x = (j.next % n) * T, y = Math.floor(j.next / n) * T;
    this._run(j.prog, j.tex, x, y, T, T, j.size);
    if (++j.next < n * n) return true;
    gl.bindTexture(gl.TEXTURE_2D, j.tex);
    gl.generateMipmap(gl.TEXTURE_2D);
    gl.bindTexture(gl.TEXTURE_2D, null);
    gl.deleteTexture(this.clouds);
    gl.deleteProgram(j.prog);
    this.clouds = j.tex;
    this._job = null;
    return false;
  }
}
