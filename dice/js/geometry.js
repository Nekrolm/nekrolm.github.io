// Dice geometry: pure math, no rendering dependencies.
// Used by the physics engine, the renderer and the node fairness test.
//
// Units: centimetres. Every die is a convex polyhedron centred at the origin
// (its centre of mass), later rounded by a sphere of radius `round`.

const PHI = (1 + Math.sqrt(5)) / 2;
const EPS = 1e-9;

// ---- tiny vector helpers (plain arrays) ------------------------------------
export const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
export const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const len = (a) => Math.hypot(a[0], a[1], a[2]);
export const normalize = (a) => scale(a, 1 / len(a));

// Quaternions are [x, y, z, w].
export function qmul(a, b) {
  return [
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
  ];
}
export function qrotate(q, v) {
  // v' = q v q*
  const [x, y, z, w] = q;
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [
    v[0] + w * tx + (y * tz - z * ty),
    v[1] + w * ty + (z * tx - x * tz),
    v[2] + w * tz + (x * ty - y * tx),
  ];
}
export const qconj = (q) => [-q[0], -q[1], -q[2], q[3]];
export function qnormalize(q) {
  const l = Math.hypot(q[0], q[1], q[2], q[3]);
  return [q[0] / l, q[1] / l, q[2] / l, q[3] / l];
}
/** Spherical interpolation from a to b (shortest arc). */
export function qslerp(a, b, t) {
  let c = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  const sgn = c < 0 ? -1 : 1;
  c = Math.abs(c);
  let ka = 1 - t;
  let kb = t;
  if (c < 0.9995) {
    const ang = Math.acos(c);
    ka = Math.sin((1 - t) * ang) / Math.sin(ang);
    kb = Math.sin(t * ang) / Math.sin(ang);
  }
  return qnormalize([ka * a[0] + sgn * kb * b[0], ka * a[1] + sgn * kb * b[1], ka * a[2] + sgn * kb * b[2], ka * a[3] + sgn * kb * b[3]]);
}
export function qFromAxisAngle(axis, angle) {
  const s = Math.sin(angle / 2);
  return [axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(angle / 2)];
}
/** Rotation taking orthonormal frame (a1, a2, a1×a2) to (b1, b2, b1×b2). */
function qFromFrames(a1, a2, b1, b2) {
  const a3 = cross(a1, a2);
  const b3 = cross(b1, b2);
  // R = B Aᵀ, columns of A and B are the frame vectors.
  const m = [0, 0, 0, 0, 0, 0, 0, 0, 0];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      m[i * 3 + j] = b1[i] * a1[j] + b2[i] * a2[j] + b3[i] * a3[j];
    }
  }
  return qFromMatrix(m);
}
function qFromMatrix(m) {
  const tr = m[0] + m[4] + m[8];
  let q;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    q = [(m[7] - m[5]) / s, (m[2] - m[6]) / s, (m[3] - m[1]) / s, s / 4];
  } else if (m[0] > m[4] && m[0] > m[8]) {
    const s = Math.sqrt(1 + m[0] - m[4] - m[8]) * 2;
    q = [s / 4, (m[1] + m[3]) / s, (m[2] + m[6]) / s, (m[7] - m[5]) / s];
  } else if (m[4] > m[8]) {
    const s = Math.sqrt(1 + m[4] - m[0] - m[8]) * 2;
    q = [(m[1] + m[3]) / s, s / 4, (m[5] + m[7]) / s, (m[2] - m[6]) / s];
  } else {
    const s = Math.sqrt(1 + m[8] - m[0] - m[4]) * 2;
    q = [(m[2] + m[6]) / s, (m[5] + m[7]) / s, s / 4, (m[3] - m[1]) / s];
  }
  return qnormalize(q);
}

// ---- raw vertex sets --------------------------------------------------------
function signs(base) {
  // all sign combinations of the non-zero coordinates
  const out = [];
  const rec = (i, cur) => {
    if (i === 3) return out.push(cur.slice());
    if (base[i] === 0) {
      cur[i] = 0;
      rec(i + 1, cur);
    } else {
      for (const s of [1, -1]) {
        cur[i] = s * base[i];
        rec(i + 1, cur);
      }
    }
  };
  rec(0, [0, 0, 0]);
  return out;
}
const cyc = (v) => [v, [v[2], v[0], v[1]], [v[1], v[2], v[0]]];

function trapezohedronVertices(apex) {
  // Pentagonal trapezohedron (d10), axis along y, ring radius 1.
  // Kite faces are planar when the zig-zag ring offset is
  //   c = apex (1 - cos 36°) / (1 + cos 36°).
  const c36 = Math.cos(Math.PI / 5);
  const c = (apex * (1 - c36)) / (1 + c36);
  const v = [
    [0, apex, 0],
    [0, -apex, 0],
  ];
  for (let k = 0; k < 10; k++) {
    const a = (k * Math.PI) / 5;
    v.push([Math.cos(a), k % 2 === 0 ? c : -c, Math.sin(a)]);
  }
  return v;
}

const RAW = {
  d4: [
    [1, 1, 1],
    [1, -1, -1],
    [-1, 1, -1],
    [-1, -1, 1],
  ],
  d6: signs([1, 1, 1]),
  d8: cyc([1, 0, 0]).flatMap(signs),
  d10: trapezohedronVertices(1.08),
  d12: [...signs([1, 1, 1]), ...cyc([0, 1 / PHI, PHI]).flatMap(signs)],
  d20: cyc([0, 1, PHI]).flatMap(signs),
};

// ---- convex polyhedron from a vertex cloud ---------------------------------
function buildFaces(verts) {
  const n = verts.length;
  const faces = [];
  const seen = [];
  for (let i = 0; i < n; i++) {
    for (let j = i + 1; j < n; j++) {
      for (let k = j + 1; k < n; k++) {
        let nrm = cross(sub(verts[j], verts[i]), sub(verts[k], verts[i]));
        const l = len(nrm);
        if (l < 1e-7) continue;
        nrm = scale(nrm, 1 / l);
        let d = dot(nrm, verts[i]);
        if (d < 0) {
          nrm = scale(nrm, -1);
          d = -d;
        }
        // supporting plane: every vertex must lie on or below it
        let ok = true;
        const on = [];
        for (let m = 0; m < n; m++) {
          const s = dot(nrm, verts[m]) - d;
          if (s > 1e-7) {
            ok = false;
            break;
          }
          if (s > -1e-7) on.push(m);
        }
        if (!ok) continue;
        if (seen.some((p) => dot(p, nrm) > 1 - 1e-7)) continue;
        seen.push(nrm);
        // order vertices counter-clockwise when seen from outside
        const centre = scale(on.reduce((a, m) => add(a, verts[m]), [0, 0, 0]), 1 / on.length);
        const u = normalize(sub(verts[on[0]], centre));
        const w = cross(nrm, u);
        on.sort((a, b) => {
          const pa = sub(verts[a], centre);
          const pb = sub(verts[b], centre);
          return Math.atan2(dot(pa, w), dot(pa, u)) - Math.atan2(dot(pb, w), dot(pb, u));
        });
        faces.push({ indices: on, normal: nrm, dist: d });
      }
    }
  }
  return faces;
}

function polygonCentroid(points, normal) {
  // area-weighted centroid of a planar convex polygon
  let area = 0;
  let c = [0, 0, 0];
  for (let i = 1; i + 1 < points.length; i++) {
    const a = 0.5 * dot(normal, cross(sub(points[i], points[0]), sub(points[i + 1], points[0])));
    area += a;
    c = add(c, scale(add(add(points[0], points[i]), points[i + 1]), a / 3));
  }
  return scale(c, 1 / area);
}

/** Volume and inertia tensor (about the origin) of a homogeneous polyhedron. */
function massProperties(verts, faces, density) {
  let vol = 0;
  const C = [0, 0, 0, 0, 0, 0, 0, 0, 0]; // ∫ x xᵀ dV
  for (const f of faces) {
    for (let i = 1; i + 1 < f.indices.length; i++) {
      const a = verts[f.indices[0]];
      const b = verts[f.indices[i]];
      const c = verts[f.indices[i + 1]];
      const v = dot(a, cross(b, c)) / 6; // tetrahedron (0, a, b, c)
      vol += v;
      const s = add(add(a, b), c);
      for (let p = 0; p < 3; p++) {
        for (let q = 0; q < 3; q++) {
          C[p * 3 + q] += (v / 20) * (a[p] * a[q] + b[p] * b[q] + c[p] * c[q] + s[p] * s[q]);
        }
      }
    }
  }
  const tr = C[0] + C[4] + C[8];
  const I = C.map((x, i) => density * ((i % 4 === 0 ? tr : 0) - x));
  return { volume: vol, mass: density * vol, inertia: I };
}

function invert3(m) {
  const [a, b, c, d, e, f, g, h, i] = m;
  const A = e * i - f * h;
  const B = -(d * i - f * g);
  const Cc = d * h - e * g;
  const det = a * A + b * B + c * Cc;
  return [
    A / det,
    (c * h - b * i) / det,
    (b * f - c * e) / det,
    B / det,
    (a * i - c * g) / det,
    (c * d - a * f) / det,
    Cc / det,
    (b * g - a * h) / det,
    (a * e - b * d) / det,
  ];
}

// ---- symmetry group ---------------------------------------------------------
/** All proper rotations mapping the vertex set onto itself, as quaternions. */
function rotationGroup(verts, faces) {
  const centreOf = (f) => scale(f.normal, f.dist);
  const f0 = faces[0];
  const a1 = f0.normal;
  const a2 = normalize(sub(verts[f0.indices[0]], centreOf(f0)));
  const group = [];
  for (const f of faces) {
    for (const vi of f.indices) {
      const b2raw = sub(verts[vi], centreOf(f));
      const b2 = normalize(b2raw);
      const q = qFromFrames(a1, a2, f.normal, b2);
      const maps = verts.every((v) => {
        const r = qrotate(q, v);
        return verts.some((w) => len(sub(r, w)) < 1e-6);
      });
      if (maps) group.push(q);
    }
  }
  return group;
}

// ---- numbering --------------------------------------------------------------
function mulberry32(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/**
 * Number the faces of a centrally symmetric die so that opposite faces add up
 * to lo + hi (the classic layout), choosing among such layouts the one that
 * spreads high and low values most evenly over the surface.
 */
function balancedNumbering(verts, faces, lo, hi) {
  const n = faces.length;
  const pairs = [];
  const used = new Array(n).fill(false);
  for (let i = 0; i < n; i++) {
    if (used[i]) continue;
    const j = faces.findIndex((f, k) => !used[k] && k !== i && dot(f.normal, faces[i].normal) < -1 + 1e-6);
    used[i] = used[j] = true;
    pairs.push([i, j]);
  }
  const vertexFaces = verts.map((_, vi) => faces.map((f, fi) => (f.indices.includes(vi) ? fi : -1)).filter((x) => x >= 0));
  const mean = (lo + hi) / 2;
  const rand = mulberry32(0xd1ce + n);
  const lows = pairs.map((_, i) => lo + i);
  let best = null;
  let bestScore = Infinity;
  for (let trial = 0; trial < 4000; trial++) {
    // Fisher–Yates shuffle of the low halves, random orientation of each pair
    for (let i = lows.length - 1; i > 0; i--) {
      const j = Math.floor(rand() * (i + 1));
      [lows[i], lows[j]] = [lows[j], lows[i]];
    }
    const values = new Array(n);
    pairs.forEach(([a, b], i) => {
      const flip = rand() < 0.5;
      values[flip ? b : a] = lows[i];
      values[flip ? a : b] = lo + hi - lows[i];
    });
    let m = [0, 0, 0];
    faces.forEach((f, i) => {
      m = add(m, scale(f.normal, values[i] - mean));
    });
    let score = dot(m, m);
    for (const fs of vertexFaces) {
      const s = fs.reduce((acc, fi) => acc + values[fi] - mean, 0);
      score += s * s;
    }
    if (score < bestScore - 1e-9) {
      bestScore = score;
      best = values;
    }
  }
  return best;
}

// ---- public die specification ----------------------------------------------
/**
 * @typedef {Object} DieSpec
 * @property {string} id
 * @property {number} sides
 * @property {number[][]} vertices      sharp polyhedron vertices
 * @property {{indices:number[], normal:number[], dist:number, centroid:number[]}[]} faces
 * @property {number} radius            circumscribed radius
 * @property {number} inradius          distance from centre to every face plane
 * @property {number} round             rounding radius
 * @property {number[][]} core          vertices of the shrunk core (core ⊕ ball = die)
 * @property {'face'|'vertex'} readout  what points up when the result is read
 * @property {number[][]} featureDirs   unit direction of each readable feature
 * @property {number[]} featureValues   value shown by each feature
 * @property {number[][]} group         rotation symmetry group (quaternions)
 * @property {number} mass
 * @property {number[]} inertia         3×3 body-frame inertia tensor
 * @property {number[]} inertiaInv
 */

const DENSITY = 1.2; // g/cm³, typical casting resin

// circumscribed radius (cm) of each die and its edge rounding radius
const SIZES = {
  d4: { radius: 1.7, round: 0.16 },
  d6: { radius: 1.42, round: 0.14 },
  d8: { radius: 1.42, round: 0.13 },
  d10: { radius: 1.42, round: 0.12 },
  d100: { radius: 1.42, round: 0.12 },
  d12: { radius: 1.42, round: 0.11 },
  d20: { radius: 1.52, round: 0.1 },
};

export const DIE_IDS = ['d4', 'd6', 'd8', 'd10', 'd100', 'd12', 'd20'];

function buildDie(id) {
  const rawId = id === 'd100' ? 'd10' : id;
  const { radius, round } = SIZES[id];
  const rmax = Math.max(...RAW[rawId].map(len));
  const vertices = RAW[rawId].map((v) => scale(v, radius / rmax));
  const faces = buildFaces(vertices);
  for (const f of faces) {
    f.centroid = polygonCentroid(
      f.indices.map((i) => vertices[i]),
      f.normal,
    );
  }
  const inradius = faces[0].dist;
  const shrink = (inradius - round) / inradius;
  const core = vertices.map((v) => scale(v, shrink));
  const mp = massProperties(vertices, faces, DENSITY);
  const group = rotationGroup(vertices, faces);

  let readout = 'face';
  let featureDirs;
  let featureValues;
  let sides;
  if (id === 'd4') {
    readout = 'vertex';
    featureDirs = vertices.map(normalize);
    featureValues = [1, 2, 3, 4];
    sides = 4;
  } else {
    featureDirs = faces.map((f) => f.normal);
    sides = faces.length;
    if (id === 'd10') {
      // faces carry 0…9, a zero reads as ten
      featureValues = balancedNumbering(vertices, faces, 0, 9);
    } else if (id === 'd100') {
      featureValues = balancedNumbering(vertices, faces, 0, 9).map((v) => v * 10);
    } else {
      featureValues = balancedNumbering(vertices, faces, 1, sides);
    }
  }

  return {
    id,
    sides,
    vertices,
    faces,
    radius,
    inradius,
    round,
    core,
    readout,
    featureDirs,
    featureValues,
    group,
    volume: mp.volume,
    mass: mp.mass,
    inertia: mp.inertia,
    inertiaInv: invert3(mp.inertia),
  };
}

const cache = new Map();
/** @returns {DieSpec} */
export function getDie(id) {
  if (!cache.has(id)) cache.set(id, buildDie(id));
  return cache.get(id);
}

/** Index of the feature (face or vertex) pointing most upwards for orientation q. */
export function upFeature(die, q) {
  const up = qrotate(qconj(q), [0, 1, 0]); // world up in the body frame
  let best = 0;
  let bestDot = -Infinity;
  for (let i = 0; i < die.featureDirs.length; i++) {
    const d = dot(die.featureDirs[i], up);
    if (d > bestDot) {
      bestDot = d;
      best = i;
    }
  }
  return best;
}

/** How squarely the die sits on a face: 1 means a face is exactly flat on the floor. */
export function flatness(die, q) {
  const up = qrotate(qconj(q), [0, 1, 0]);
  let m = -Infinity;
  for (const f of die.faces) m = Math.max(m, -dot(f.normal, up));
  return m;
}

/**
 * A symmetry rotation g of the die with g·dir[from] = dir[to].
 * Rendering the die with orientation q·g instead of q leaves its shape where
 * it was but shows feature `from` where feature `to` used to be.
 */
export function symmetryMapping(die, from, to) {
  let best = null;
  for (const g of die.group) {
    if (dot(qrotate(g, die.featureDirs[from]), die.featureDirs[to]) > 1 - 1e-6) {
      if (!best || Math.abs(g[3]) > Math.abs(best[3])) best = g; // smallest angle
    }
  }
  return best;
}

/**
 * Where the numeral of a face sits and which way is up for it (body frame).
 * Not used for the d4, whose faces carry three numerals each.
 */
export function labelFrame(die, faceIndex) {
  const f = die.faces[faceIndex];
  const inPlane = (v) => normalize(sub(v, scale(f.normal, dot(v, f.normal))));
  if (die.id === 'd6') {
    const mid = scale(add(die.vertices[f.indices[0]], die.vertices[f.indices[1]]), 0.5);
    return { centre: f.centroid, up: inPlane(sub(mid, f.centroid)) };
  }
  if (die.id === 'd10' || die.id === 'd100') {
    // top of the numeral towards the pole of the trapezohedron
    const pole = f.indices.map((i) => die.vertices[i]).reduce((p, q) => (Math.abs(q[1]) > Math.abs(p[1]) ? q : p));
    const up = inPlane(sub(pole, f.centroid));
    return { centre: add(f.centroid, scale(up, -0.06 * die.inradius)), up };
  }
  const up = inPlane(sub(die.vertices[f.indices[0]], f.centroid));
  const drop = die.id === 'd12' ? 0 : -0.04 * die.inradius;
  return { centre: add(f.centroid, scale(up, drop)), up };
}

/**
 * Orientation that rests the die with the given feature up, turned so that
 * its numeral reads upright for a viewer looking from +z.
 */
export function restingOrientation(die, feature) {
  const dir = die.featureDirs[feature];
  // pick any vector not parallel to dir to complete the frame
  const helper = Math.abs(dir[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0];
  const side = normalize(cross(dir, helper));
  const q = qFromFrames(dir, side, [0, 1, 0], [0, 0, 1]);
  // d4: turn one of the three visible faces towards the viewer instead
  const ref = die.readout === 'vertex' ? scale(die.faces.find((f) => f.indices.includes(feature)).normal, -1) : labelFrame(die, feature).up;
  const w = qrotate(q, ref);
  const yaw = Math.PI - Math.atan2(w[0], w[2]);
  return qmul(qFromAxisAngle([0, 1, 0], yaw), q);
}

/** Height of the centre above the floor when resting on a face. */
export function restHeight(die) {
  return die.inradius;
}

/** Text shown on a feature and the value reported for it. */
export function featureLabel(die, feature) {
  const v = die.featureValues[feature];
  if (die.id === 'd100') return v === 0 ? '00' : String(v);
  return String(v);
}
export function featureResult(die, feature) {
  const v = die.featureValues[feature];
  if (die.id === 'd10') return v === 0 ? 10 : v;
  return v;
}
