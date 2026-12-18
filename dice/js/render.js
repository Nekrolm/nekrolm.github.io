// Rendering: the tray, the lights and the die itself.

import * as THREE from '../lib/three/three.module.min.js';
import { add, sub, scale, dot, cross, normalize, len, featureLabel, labelFrame } from './geometry.js';

// ---- die skins --------------------------------------------------------------
export const SKINS = [
  { id: 'obsidian', a: '#07060c', b: '#2b1a55', vein: '#d9b25c', veinAmount: 0.9, ink: '#f0cf7a', inkMetal: 1, scale: 0.9 },
  { id: 'ruby', a: '#2a0206', b: '#b3121f', vein: '#ffcf87', veinAmount: 0.55, ink: '#ffe2a0', inkMetal: 1, scale: 0.8 },
  { id: 'sapphire', a: '#06123d', b: '#1f6fd0', vein: '#c9ecff', veinAmount: 0.6, ink: '#f4f7fb', inkMetal: 0.9, scale: 0.85 },
  { id: 'amethyst', a: '#1c0b33', b: '#8a3fd1', vein: '#ffd9f4', veinAmount: 0.5, ink: '#f7e6b0', inkMetal: 1, scale: 1.0 },
  { id: 'bone', a: '#efe6d0', b: '#cbb890', vein: '#7a5a34', veinAmount: 0.35, ink: '#3b0d0d', inkMetal: 0, scale: 1.3 },
];

// ---- rounded polyhedron -----------------------------------------------------
function slerpDir(a, b, t) {
  const c = Math.min(1, Math.max(-1, dot(a, b)));
  const ang = Math.acos(c);
  if (ang < 1e-6) return a;
  const s = Math.sin(ang);
  return add(scale(a, Math.sin((1 - t) * ang) / s), scale(b, Math.sin(t * ang) / s));
}

/**
 * Surface of (core polyhedron ⊕ ball): flat faces, cylindrical edges and
 * spherical corners. Every point is core vertex + r·direction, and that
 * direction is also its normal.
 */
function roundedGeometry(die) {
  const K = 5; // segments across an edge
  const L = 3; // rings in a corner patch
  const r = die.round;
  const pos = [];
  const nrm = [];
  const tri = (a, b, c) => {
    // a, b, c are [coreIndex, dir]; fix winding so the triangle faces outwards
    const P = [a, b, c].map(([i, d]) => add(die.core[i], scale(d, r)));
    const n = cross(sub(P[1], P[0]), sub(P[2], P[0]));
    const order = dot(n, add(add(P[0], P[1]), P[2])) >= 0 ? [0, 1, 2] : [0, 2, 1];
    for (const k of order) {
      pos.push(...P[k]);
      nrm.push(...[a, b, c][k][1]);
    }
  };

  // faces
  for (const f of die.faces) {
    for (let i = 1; i + 1 < f.indices.length; i++) {
      tri([f.indices[0], f.normal], [f.indices[i], f.normal], [f.indices[i + 1], f.normal]);
    }
  }
  // edges
  const edgeFaces = new Map();
  die.faces.forEach((f, fi) => {
    f.indices.forEach((a, k) => {
      const b = f.indices[(k + 1) % f.indices.length];
      const key = a < b ? `${a},${b}` : `${b},${a}`;
      if (!edgeFaces.has(key)) edgeFaces.set(key, []);
      edgeFaces.get(key).push(fi);
    });
  });
  for (const [key, [fa, fb]] of edgeFaces) {
    const [i, j] = key.split(',').map(Number);
    const na = die.faces[fa].normal;
    const nb = die.faces[fb].normal;
    for (let s = 0; s < K; s++) {
      const d0 = slerpDir(na, nb, s / K);
      const d1 = slerpDir(na, nb, (s + 1) / K);
      tri([i, d0], [j, d0], [j, d1]);
      tri([i, d0], [j, d1], [i, d1]);
    }
  }
  // corners
  die.vertices.forEach((v, vi) => {
    const axis = normalize(v);
    const around = die.faces.filter((f) => f.indices.includes(vi));
    const helper = normalize(sub(around[0].normal, scale(axis, dot(around[0].normal, axis))));
    const side = cross(axis, helper);
    around.sort((p, q) => Math.atan2(dot(p.normal, side), dot(p.normal, helper)) - Math.atan2(dot(q.normal, side), dot(q.normal, helper)));
    const centre = normalize(around.reduce((acc, f) => add(acc, f.normal), [0, 0, 0]));
    const rim = [];
    around.forEach((f, k) => {
      const g = around[(k + 1) % around.length];
      for (let s = 0; s < K; s++) rim.push(slerpDir(f.normal, g.normal, s / K));
    });
    for (let ring = 0; ring < L; ring++) {
      const t0 = ring / L;
      const t1 = (ring + 1) / L;
      for (let k = 0; k < rim.length; k++) {
        const a = rim[k];
        const b = rim[(k + 1) % rim.length];
        const a1 = normalize(slerpDir(centre, a, t1));
        const b1 = normalize(slerpDir(centre, b, t1));
        if (ring === 0) {
          tri([vi, centre], [vi, a1], [vi, b1]);
        } else {
          const a0 = normalize(slerpDir(centre, a, t0));
          const b0 = normalize(slerpDir(centre, b, t0));
          tri([vi, a0], [vi, a1], [vi, b1]);
          tri([vi, a0], [vi, b1], [vi, b0]);
        }
      }
    }
  });

  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('normal', new THREE.Float32BufferAttribute(nrm, 3));
  g.computeBoundingSphere();
  return g;
}

// ---- numerals ---------------------------------------------------------------
const CELL = 192;
const COLS = 6;

/** Which labels need the "this way up" underline: sixes and nines that could be confused. */
function labelKey(die, feature) {
  const text = featureLabel(die, feature);
  const ambiguous = ['d10', 'd12', 'd20'].includes(die.id) && (text === '6' || text === '9');
  return ambiguous ? text + '_' : text;
}

function buildAtlas(dice) {
  const keys = [];
  for (const die of dice) {
    for (let i = 0; i < die.featureDirs.length; i++) {
      const k = labelKey(die, i);
      if (!keys.includes(k)) keys.push(k);
    }
  }
  const rows = Math.ceil(keys.length / COLS);
  const canvas = document.createElement('canvas');
  canvas.width = COLS * CELL;
  canvas.height = rows * CELL;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#fff';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'alphabetic';
  const cells = new Map();
  keys.forEach((key, n) => {
    const col = n % COLS;
    const row = Math.floor(n / COLS);
    const text = key.replace('_', '');
    const underline = key.endsWith('_');
    let px = CELL * 0.8;
    ctx.font = `700 ${px}px Cinzel, Georgia, serif`;
    let m = ctx.measureText(text);
    const fit = Math.min(1, (CELL * 0.92) / m.width);
    if (fit < 1) {
      px *= fit;
      ctx.font = `700 ${px}px Cinzel, Georgia, serif`;
      m = ctx.measureText(text);
    }
    const h = m.actualBoundingBoxAscent + m.actualBoundingBoxDescent;
    const cx = col * CELL + CELL / 2;
    const cy = row * CELL + CELL / 2 - (underline ? CELL * 0.05 : 0);
    const baseline = cy + h / 2 - m.actualBoundingBoxDescent;
    ctx.fillText(text, cx, baseline);
    if (underline) {
      const w = m.width * 0.78;
      ctx.fillRect(cx - w / 2, baseline + CELL * 0.07, w, CELL * 0.055);
    }
    cells.set(key, { u0: col / COLS, u1: (col + 1) / COLS, v1: 1 - row / rows, v0: 1 - (row + 1) / rows });
  });
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  texture.generateMipmaps = true;
  texture.minFilter = THREE.LinearMipmapLinearFilter;
  return { texture, cells };
}

/** Distance from a point to the nearest edge line of a face, in the face plane. */
function clearance(die, face, p) {
  let best = Infinity;
  const pts = face.indices.map((i) => die.vertices[i]);
  for (let i = 0; i < pts.length; i++) {
    const a = pts[i];
    const b = pts[(i + 1) % pts.length];
    const e = normalize(sub(b, a));
    const d = sub(p, a);
    best = Math.min(best, len(sub(d, scale(e, dot(d, e)))));
  }
  return best;
}

function labelsGeometry(die, atlas) {
  const pos = [];
  const uv = [];
  const nrm = [];
  const quad = (centre, up, n, half, key) => {
    const right = cross(up, n);
    const c = add(centre, scale(n, 0.004));
    const { u0, u1, v0, v1 } = atlas.cells.get(key);
    const corner = (sx, sy) => add(c, add(scale(right, sx * half), scale(up, sy * half)));
    const P = [corner(-1, -1), corner(1, -1), corner(1, 1), corner(-1, 1)];
    const T = [
      [u0, v0],
      [u1, v0],
      [u1, v1],
      [u0, v1],
    ];
    for (const k of [0, 1, 2, 0, 2, 3]) {
      pos.push(...P[k]);
      uv.push(...T[k]);
      nrm.push(...n);
    }
  };
  const inPlane = (v, n) => normalize(sub(v, scale(n, dot(v, n))));

  if (die.readout === 'vertex') {
    // d4: every face shows, next to each corner, the value of that corner
    for (const f of die.faces) {
      const rho = clearance(die, f, f.centroid);
      for (const vi of f.indices) {
        const toCorner = sub(die.vertices[vi], f.centroid);
        const centre = add(f.centroid, scale(toCorner, 0.38));
        quad(centre, inPlane(toCorner, f.normal), f.normal, rho * 0.62, labelKey(die, vi));
      }
    }
  } else {
    const size = { d6: 0.78, d8: 0.95, d10: 0.95, d100: 1.0, d12: 0.84, d20: 1.08 }[die.id];
    die.faces.forEach((f, fi) => {
      const { centre, up } = labelFrame(die, fi);
      quad(centre, up, f.normal, clearance(die, f, centre) * size, labelKey(die, fi));
    });
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('normal', new THREE.Float32BufferAttribute(nrm, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  return g;
}

// ---- materials --------------------------------------------------------------
const NOISE_GLSL = /* glsl */ `
uniform vec3 uColA;
uniform vec3 uColB;
uniform vec3 uColVein;
uniform float uVeinAmount;
uniform float uPatternScale;
uniform float uSeed;
varying vec3 vObjPos;
float diceVein = 0.0;
float diceHash(vec3 p) {
  p = fract(p * 0.3183099 + vec3(0.1, 0.2, 0.3));
  p *= 17.0;
  return fract(p.x * p.y * p.z * (p.x + p.y + p.z));
}
float diceNoise(vec3 x) {
  vec3 i = floor(x);
  vec3 f = fract(x);
  f = f * f * (3.0 - 2.0 * f);
  return mix(
    mix(mix(diceHash(i), diceHash(i + vec3(1, 0, 0)), f.x), mix(diceHash(i + vec3(0, 1, 0)), diceHash(i + vec3(1, 1, 0)), f.x), f.y),
    mix(mix(diceHash(i + vec3(0, 0, 1)), diceHash(i + vec3(1, 0, 1)), f.x), mix(diceHash(i + vec3(0, 1, 1)), diceHash(i + vec3(1, 1, 1)), f.x), f.y),
    f.z);
}
float diceFbm(vec3 p) {
  float a = 0.5;
  float s = 0.0;
  for (int i = 0; i < 4; i++) {
    s += a * diceNoise(p);
    p = p * 2.03 + vec3(13.1, 7.7, 3.3);
    a *= 0.5;
  }
  return s;
}
`;

function bodyMaterial() {
  const m = new THREE.MeshPhysicalMaterial({
    color: 0xffffff,
    roughness: 0.24,
    metalness: 0,
    clearcoat: 1,
    clearcoatRoughness: 0.06,
    envMapIntensity: 1.15,
  });
  m.userData.uniforms = {
    uColA: { value: new THREE.Color() },
    uColB: { value: new THREE.Color() },
    uColVein: { value: new THREE.Color() },
    uVeinAmount: { value: 0.5 },
    uPatternScale: { value: 1 },
    uSeed: { value: 0 },
  };
  m.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, m.userData.uniforms);
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nvarying vec3 vObjPos;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvObjPos = position;');
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', '#include <common>\n' + NOISE_GLSL)
      .replace(
        '#include <color_fragment>',
        /* glsl */ `#include <color_fragment>
        {
          // marbled resin: two tones mixed by domain-warped noise, with thin metallic veins
          vec3 q = vObjPos * uPatternScale + vec3(uSeed);
          vec3 w = vec3(diceFbm(q), diceFbm(q + vec3(5.2, 1.3, 2.8)), diceFbm(q + vec3(1.7, 9.2, 4.1)));
          float n = diceFbm(q + 2.6 * w);
          float swirl = smoothstep(0.34, 0.66, n);
          float v = diceFbm(q * 1.6 + 3.1 * w.zxy);
          diceVein = uVeinAmount * pow(1.0 - min(1.0, abs(v - 0.47) * 26.0), 2.0);
          diffuseColor.rgb = mix(mix(uColA, uColB, swirl), uColVein, diceVein);
        }`,
      )
      .replace('#include <roughnessmap_fragment>', '#include <roughnessmap_fragment>\nroughnessFactor = mix(roughnessFactor, 0.32, diceVein);')
      .replace('#include <metalnessmap_fragment>', '#include <metalnessmap_fragment>\nmetalnessFactor = mix(metalnessFactor, 0.9, diceVein);');
  };
  return m;
}

function noiseCanvas(size, draw) {
  const c = document.createElement('canvas');
  c.width = c.height = size;
  draw(c.getContext('2d'), size);
  return c;
}

function feltTexture() {
  const canvas = noiseCanvas(256, (ctx, s) => {
    const img = ctx.createImageData(s, s);
    for (let i = 0; i < s * s; i++) {
      const v = 150 + Math.random() * 105;
      img.data[i * 4] = img.data[i * 4 + 1] = img.data[i * 4 + 2] = v;
      img.data[i * 4 + 3] = 255;
    }
    ctx.putImageData(img, 0, 0);
    // short fibres
    ctx.globalAlpha = 0.18;
    for (let i = 0; i < 2600; i++) {
      const x = Math.random() * s;
      const y = Math.random() * s;
      const a = Math.random() * Math.PI;
      ctx.strokeStyle = Math.random() < 0.5 ? '#fff' : '#666';
      ctx.beginPath();
      ctx.moveTo(x, y);
      ctx.lineTo(x + Math.cos(a) * 5, y + Math.sin(a) * 5);
      ctx.stroke();
    }
  });
  const t = new THREE.CanvasTexture(canvas);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 4;
  return t;
}

function woodTexture() {
  const canvas = noiseCanvas(512, (ctx, s) => {
    ctx.fillStyle = '#7d5433';
    ctx.fillRect(0, 0, s, s);
    for (let i = 0; i < 260; i++) {
      const y = Math.random() * s;
      const light = Math.random();
      ctx.strokeStyle = light < 0.5 ? `rgba(40,20,8,${0.08 + Math.random() * 0.22})` : `rgba(190,130,80,${0.05 + Math.random() * 0.12})`;
      ctx.lineWidth = 0.5 + Math.random() * 2.5;
      ctx.beginPath();
      ctx.moveTo(0, y);
      const wob = 3 + Math.random() * 6;
      for (let x = 0; x <= s; x += 16) ctx.lineTo(x, y + Math.sin(x * 0.012 + i) * wob);
      ctx.stroke();
    }
  });
  const t = new THREE.CanvasTexture(canvas);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 4;
  return t;
}

/** A small studio made of glowing panels, baked into the reflection map. */
function environment(renderer) {
  const env = new THREE.Scene();
  const panel = (color, strength, w, h, position) => {
    const mat = new THREE.MeshBasicMaterial({ color: new THREE.Color(color).multiplyScalar(strength), side: THREE.DoubleSide });
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(w, h), mat);
    mesh.position.set(...position);
    mesh.lookAt(0, 0, 0);
    env.add(mesh);
  };
  const room = new THREE.Mesh(new THREE.BoxGeometry(60, 60, 60), new THREE.MeshBasicMaterial({ color: 0x0c0a0d, side: THREE.BackSide }));
  env.add(room);
  panel('#ffd9a8', 14, 14, 9, [-10, 22, 8]); // warm key, like a lamp over the table
  panel('#8fb4ff', 5, 10, 16, [24, 6, -10]); // cool window
  panel('#ffb070', 3, 22, 5, [0, 2, 26]); // low warm glow
  panel('#ffffff', 9, 3, 3, [10, 18, 14]); // small sparkle
  panel('#c8a4ff', 2.5, 12, 12, [-24, 8, -14]);
  const pmrem = new THREE.PMREMGenerator(renderer);
  const target = pmrem.fromScene(env, 0.035);
  pmrem.dispose();
  env.traverse((o) => {
    if (o.isMesh) {
      o.geometry.dispose();
      o.material.dispose();
    }
  });
  return target.texture;
}

// ---- the view ---------------------------------------------------------------
const WALL_HEIGHT = 2.4;
const WALL_THICKNESS = 0.9;
const TRAY_SHORT = 10; // cm, inner short side of the tray
const TILT = (22 * Math.PI) / 180; // camera tilt from vertical

export class View {
  constructor(canvas) {
    this.canvas = canvas;
    const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.05;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFShadowMap;
    this.renderer = renderer;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color('#0b090d');
    scene.environment = environment(renderer);
    scene.environmentIntensity = 0.85;
    this.scene = scene;

    this.camera = new THREE.PerspectiveCamera(26, 1, 1, 400);

    // lights: a warm lamp from the upper left, a cool rim from behind
    scene.add(new THREE.HemisphereLight(0xfff0dc, 0x2a2233, 0.7));
    const key = new THREE.SpotLight(0xffddb0, 3.4, 0, 0.62, 0.85, 0);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.bias = -0.0004;
    key.shadow.normalBias = 0.02;
    key.shadow.radius = 5;
    key.shadow.camera.near = 10;
    key.shadow.camera.far = 120;
    scene.add(key, key.target);
    this.key = key;
    const rim = new THREE.DirectionalLight(0x86a9ff, 1.1);
    rim.position.set(14, 12, -22);
    scene.add(rim);

    // table and tray
    this.felt = new THREE.MeshPhysicalMaterial({ color: '#1f5a41', roughness: 1, sheen: 1, sheenColor: new THREE.Color('#6fd6a6'), sheenRoughness: 0.5, map: feltTexture(), envMapIntensity: 0.2 });
    this.wood = new THREE.MeshPhysicalMaterial({ color: '#b89270', roughness: 0.42, clearcoat: 0.6, clearcoatRoughness: 0.25, map: woodTexture(), envMapIntensity: 0.7 });
    const table = new THREE.Mesh(new THREE.PlaneGeometry(600, 600), new THREE.MeshStandardMaterial({ color: '#130f12', roughness: 0.85, envMapIntensity: 0.25 }));
    table.rotation.x = -Math.PI / 2;
    table.position.y = -0.5;
    table.receiveShadow = true;
    scene.add(table);
    this.trayGroup = new THREE.Group();
    scene.add(this.trayGroup);

    // die
    this.dieGroup = new THREE.Group();
    scene.add(this.dieGroup);
    this.body = new THREE.Mesh(new THREE.BufferGeometry(), bodyMaterial());
    this.body.castShadow = true;
    this.body.receiveShadow = true;
    this.labels = new THREE.Mesh(
      new THREE.BufferGeometry(),
      new THREE.MeshStandardMaterial({ transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2, roughness: 0.3, envMapIntensity: 1.3 }),
    );
    this.dieGroup.add(this.body, this.labels);

    this.geometryCache = new Map();
    this.raycaster = new THREE.Raycaster();
    this.tray = { halfW: TRAY_SHORT / 2, halfD: TRAY_SHORT / 2 };
    this.atlas = null;
    this.skin = SKINS[0];
  }

  /** Draw the numeral atlas; call once the display font has loaded. */
  setDice(dice) {
    this.atlas = buildAtlas(dice);
    this.labels.material.map = this.atlas.texture;
    this.labels.material.needsUpdate = true;
  }

  setDie(die) {
    if (!this.geometryCache.has(die.id)) {
      this.geometryCache.set(die.id, { body: roundedGeometry(die), labels: labelsGeometry(die, this.atlas) });
    }
    const g = this.geometryCache.get(die.id);
    this.body.geometry = g.body;
    this.labels.geometry = g.labels;
    this.die = die;
    this.applySkin();
  }

  setSkin(id) {
    this.skin = SKINS.find((s) => s.id === id) || SKINS[0];
    this.applySkin();
  }

  applySkin() {
    const s = this.skin;
    const u = this.body.material.userData.uniforms;
    u.uColA.value.set(s.a);
    u.uColB.value.set(s.b);
    u.uColVein.value.set(s.vein);
    u.uVeinAmount.value = s.veinAmount;
    u.uPatternScale.value = s.scale;
    u.uSeed.value = this.die ? this.die.sides * 1.37 : 0;
    // foil numerals: partly metallic, with a little glow of their own so they stay legible in shadow
    const lm = this.labels.material;
    lm.color.set(s.ink);
    lm.metalness = 0.45 * s.inkMetal;
    lm.roughness = s.inkMetal > 0 ? 0.3 : 0.6;
    lm.emissive.set(s.ink);
    lm.emissiveIntensity = 0.3 * s.inkMetal;
  }

  /** Fit renderer, tray and camera to the canvas size. Returns the tray half-extents. */
  layout(width, height) {
    this.renderer.setSize(width, height, false);
    const aspect = width / height;
    let w = TRAY_SHORT;
    let d = TRAY_SHORT;
    if (aspect < 1) d = TRAY_SHORT * Math.min(1.75, Math.max(1, 0.98 / aspect));
    else w = TRAY_SHORT * Math.min(2.0, Math.max(1, aspect * 0.86));
    this.tray = { halfW: w / 2, halfD: d / 2 };
    this.buildTray();
    this.fitCamera(aspect);
    return this.tray;
  }

  buildTray() {
    const g = this.trayGroup;
    for (const m of [...g.children]) {
      m.geometry.dispose();
      g.remove(m);
    }
    const { halfW, halfD } = this.tray;
    const w = halfW * 2;
    const d = halfD * 2;
    const t = WALL_THICKNESS;
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(w, d), this.felt);
    floor.rotation.x = -Math.PI / 2;
    floor.receiveShadow = true;
    this.felt.map.repeat.set(w / 5, d / 5);
    g.add(floor);
    const wall = (sx, sz, px, pz) => {
      const geo = new THREE.BoxGeometry(sx, WALL_HEIGHT + 0.5, sz);
      // run the wood grain along the wall
      const uv = geo.attributes.uv;
      const long = Math.max(sx, sz) / 12;
      for (let i = 0; i < uv.count; i++) {
        const faceAlongX = sx > sz;
        const u = uv.getX(i);
        const v = uv.getY(i);
        const side = Math.floor(i / 4); // 0,1: ±x faces, 2,3: ±y, 4,5: ±z
        const horizontalIsLong = side >= 2 ? faceAlongX : !faceAlongX;
        if (side === 2 || side === 3) uv.setXY(i, faceAlongX ? u * long : v * long, (faceAlongX ? v : u) * 0.12);
        else uv.setXY(i, horizontalIsLong ? u * long : u * 0.12, v * 0.3);
      }
      const m = new THREE.Mesh(geo, this.wood);
      m.position.set(px, (WALL_HEIGHT - 0.5) / 2, pz);
      m.castShadow = true;
      m.receiveShadow = true;
      g.add(m);
    };
    wall(w + 2 * t, t, 0, -(halfD + t / 2));
    wall(w + 2 * t, t, 0, halfD + t / 2);
    wall(t, d, -(halfW + t / 2), 0);
    wall(t, d, halfW + t / 2, 0);

    this.key.position.set(-halfW * 0.7 - 3, 36, halfD * 0.5 + 5);
    this.key.target.position.set(0, 0, 0);
    this.key.angle = Math.atan((Math.hypot(halfW, halfD) + 5) / 34);
  }

  fitCamera(aspect) {
    const cam = this.camera;
    cam.aspect = aspect;
    cam.updateProjectionMatrix();
    const { halfW, halfD } = this.tray;
    const ow = halfW + WALL_THICKNESS;
    const od = halfD + WALL_THICKNESS;
    const corners = [];
    for (const x of [-ow, ow]) for (const z of [-od, od]) for (const y of [0, WALL_HEIGHT]) corners.push(new THREE.Vector3(x, y, z));
    const dir = new THREE.Vector3(0, Math.cos(TILT), Math.sin(TILT));
    const v = new THREE.Vector3();
    const extents = (dist, shift) => {
      cam.position.set(0, 0, shift).addScaledVector(dir, dist);
      cam.lookAt(0, 0, shift);
      cam.updateMatrixWorld();
      let xMax = 0;
      let yMin = Infinity;
      let yMax = -Infinity;
      for (const c of corners) {
        v.copy(c).project(cam);
        xMax = Math.max(xMax, Math.abs(v.x));
        yMin = Math.min(yMin, v.y);
        yMax = Math.max(yMax, v.y);
      }
      return { xMax, yMin, yMax };
    };
    let lo = 5;
    let hi = 400;
    let shift = 0;
    for (let i = 0; i < 40; i++) {
      const dist = (lo + hi) / 2;
      // centre the tray vertically for this distance
      for (let k = 0; k < 6; k++) {
        const e = extents(dist, shift);
        shift -= ((e.yMin + e.yMax) / 2) * dist * Math.tan((cam.fov * Math.PI) / 360) * 0.9;
      }
      const e = extents(dist, shift);
      if (e.xMax > 0.97 || e.yMax > 0.97) lo = dist;
      else hi = dist;
    }
    extents(hi, shift);
    this.cameraHeight = cam.position.y;
  }

  setPose(pos, quat) {
    this.dieGroup.position.set(pos[0], pos[1], pos[2]);
    this.dieGroup.quaternion.set(quat[0], quat[1], quat[2], quat[3]);
  }

  /** Point where the view ray through a screen position crosses the plane y = height. */
  pick(clientX, clientY, height) {
    const rect = this.canvas.getBoundingClientRect();
    const ndc = new THREE.Vector2(((clientX - rect.left) / rect.width) * 2 - 1, -((clientY - rect.top) / rect.height) * 2 + 1);
    this.raycaster.setFromCamera(ndc, this.camera);
    const { origin, direction } = this.raycaster.ray;
    if (Math.abs(direction.y) < 1e-6) return null;
    const t = (height - origin.y) / direction.y;
    if (t <= 0) return null;
    return [origin.x + direction.x * t, origin.z + direction.z * t];
  }

  render() {
    this.renderer.render(this.scene, this.camera);
  }
}
