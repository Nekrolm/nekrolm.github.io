// Rigid-body simulation of a single rounded die in a tray.
//
// The die is the Minkowski sum of a convex core polyhedron and a ball of
// radius r, so against a plane it can only touch with one of the "corner
// balls". The tray is a floor (y = 0) and four vertical walls of unlimited
// height. Everything here is plain math: the same code runs in the page and
// in the node fairness test.
//
// Units: cm, g, s. The equations are spelled out in the in-app help (help.js).

import { flatness } from './geometry.js';

export const PHYS = {
  g: 981, // gravity, cm/s²
  h: 1 / 2000, // integration step, s
  iterations: 10, // projected Gauss–Seidel sweeps per step
  floor: { e: 0.6, mu: 0.3 }, // restitution, Coulomb friction: thin felt over wood
  wall: { e: 0.5, mu: 0.1 }, // polished wooden walls
  restSpeed: 12, // cm/s, impacts slower than this do not bounce
  linDrag: 0.05, // 1/s, air drag on velocity
  angDrag: 0.35, // 1/s, air drag on angular velocity
  spinDrag: 9, // 1/s, drilling friction about the contact normal
  margin: 0.02, // cm, contacts are created this far ahead of touching
  slop: 0.002, // cm, penetration left uncorrected
  sleepSpeed: 1.5, // cm/s
  sleepSpin: 0.6, // rad/s
  sleepTime: 0.12, // s of calm before the die is declared at rest
  flatCos: 0.99995, // a face counts as flat on the floor above this cosine
  stuckTime: 0.25, // s of calm without lying flat before a nudge
  maxSpin: 120, // rad/s safety clamp
};

const MAX_CONTACTS = 64;

export class Simulation {
  /**
   * @param {import('./geometry.js').DieSpec} die
   * @param {{halfW:number, halfD:number}} tray  inner half-extents along x and z
   * @param {() => number} [random] uniform [0,1) source, used only to nudge a cocked die
   */
  constructor(die, tray, random = Math.random) {
    this.random = random;
    this.pos = new Float64Array(3);
    this.vel = new Float64Array(3);
    this.quat = new Float64Array([0, 0, 0, 1]);
    this.omega = new Float64Array(3);
    this.R = new Float64Array(9);
    this.Iinv = new Float64Array(9);
    this.arms = null;
    // contact buffers
    this.cN = new Float64Array(MAX_CONTACTS * 3); // normal
    this.cR = new Float64Array(MAX_CONTACTS * 3); // arm from centre of mass
    this.cT = new Float64Array(MAX_CONTACTS * 6); // two tangents
    this.cK = new Float64Array(MAX_CONTACTS * 3); // effective masses n, t1, t2
    this.cL = new Float64Array(MAX_CONTACTS * 3); // accumulated impulses
    this.cTarget = new Float64Array(MAX_CONTACTS); // wanted normal velocity
    this.cMu = new Float64Array(MAX_CONTACTS);
    this.nContacts = 0;
    this.planes = [];
    this.setDie(die);
    this.setTray(tray);
    this.reset();
  }

  setDie(die) {
    this.die = die;
    this.core = Float64Array.from(die.core.flat());
    this.arms = new Float64Array(this.core.length);
    this.nearGap = new Float64Array(this.core.length / 3);
    this.nearIdx = new Int32Array(this.core.length / 3);
    this.radius = die.round;
    this.invMass = 1 / die.mass;
    const I = die.inertia;
    // isotropic inertia (all Platonic dice) has no gyroscopic term
    this.isotropic = Math.abs(I[0] - I[4]) < 1e-9 * I[0] && Math.abs(I[0] - I[8]) < 1e-9 * I[0];
  }

  setTray(tray) {
    this.tray = { ...tray };
    const { floor, wall } = PHYS;
    this.planes = [
      { n: [0, 1, 0], d: 0, ...floor, isFloor: true },
      { n: [1, 0, 0], d: -tray.halfW, ...wall },
      { n: [-1, 0, 0], d: -tray.halfW, ...wall },
      { n: [0, 0, 1], d: -tray.halfD, ...wall },
      { n: [0, 0, -1], d: -tray.halfD, ...wall },
    ];
  }

  reset() {
    this.time = 0;
    this.calm = 0;
    this.stuck = 0;
    this.asleep = false;
    this.onFloor = false;
    this.nudges = 0;
    this.impacts = 0;
  }

  /** Place the die with the given state and start simulating. */
  launch(pos, quat, vel, omega) {
    this.pos.set(pos);
    this.quat.set(quat);
    this.vel.set(vel);
    this.omega.set(omega);
    this.reset();
  }

  /** Put the die to rest immediately in the given pose. */
  rest(pos, quat) {
    this.pos.set(pos);
    this.quat.set(quat);
    this.vel.fill(0);
    this.omega.fill(0);
    this.reset();
    this.asleep = true;
  }

  _updateRotation() {
    const q = this.quat;
    const x = q[0], y = q[1], z = q[2], w = q[3];
    const R = this.R;
    R[0] = 1 - 2 * (y * y + z * z);
    R[1] = 2 * (x * y - z * w);
    R[2] = 2 * (x * z + y * w);
    R[3] = 2 * (x * y + z * w);
    R[4] = 1 - 2 * (x * x + z * z);
    R[5] = 2 * (y * z - x * w);
    R[6] = 2 * (x * z - y * w);
    R[7] = 2 * (y * z + x * w);
    R[8] = 1 - 2 * (x * x + y * y);
    // world arms of the core vertices
    const c = this.core, a = this.arms;
    for (let i = 0; i < c.length; i += 3) {
      const cx = c[i], cy = c[i + 1], cz = c[i + 2];
      a[i] = R[0] * cx + R[1] * cy + R[2] * cz;
      a[i + 1] = R[3] * cx + R[4] * cy + R[5] * cz;
      a[i + 2] = R[6] * cx + R[7] * cy + R[8] * cz;
    }
    // world inverse inertia  R I_b⁻¹ Rᵀ
    const B = this.die.inertiaInv;
    const M = this.Iinv;
    if (this.isotropic) {
      M.fill(0);
      M[0] = M[4] = M[8] = B[0];
    } else {
      const t = new Array(9);
      for (let i = 0; i < 3; i++) {
        for (let j = 0; j < 3; j++) {
          t[i * 3 + j] = R[i * 3] * B[j] + R[i * 3 + 1] * B[3 + j] + R[i * 3 + 2] * B[6 + j];
        }
      }
      for (let i = 0; i < 3; i++) {
        for (let j = 0; j < 3; j++) {
          M[i * 3 + j] = t[i * 3] * R[j * 3] + t[i * 3 + 1] * R[j * 3 + 1] + t[i * 3 + 2] * R[j * 3 + 2];
        }
      }
    }
  }

  /** Advance the simulation by one fixed step PHYS.h. */
  step() {
    if (this.asleep) return;
    const h = PHYS.h;
    const v = this.vel, w = this.omega, p = this.pos, q = this.quat;

    this._updateRotation();

    // --- external forces: gravity, drag, gyroscopic torque -----------------
    v[1] -= PHYS.g * h;
    const kv = 1 - PHYS.linDrag * h;
    const kw = 1 - PHYS.angDrag * h;
    v[0] *= kv; v[1] *= kv; v[2] *= kv;
    w[0] *= kw; w[1] *= kw; w[2] *= kw;
    if (!this.isotropic) this._gyroscopic(h);

    // --- contacts -----------------------------------------------------------
    this._collectContacts(h);
    if (this.nContacts > 0) this._solveContacts();

    const wl = Math.hypot(w[0], w[1], w[2]);
    if (wl > PHYS.maxSpin) {
      const s = PHYS.maxSpin / wl;
      w[0] *= s; w[1] *= s; w[2] *= s;
    }

    // --- integrate pose -----------------------------------------------------
    p[0] += v[0] * h; p[1] += v[1] * h; p[2] += v[2] * h;
    // q̇ = ½ (ω, 0) ⊗ q
    const qx = q[0], qy = q[1], qz = q[2], qw = q[3];
    const hx = 0.5 * h * w[0], hy = 0.5 * h * w[1], hz = 0.5 * h * w[2];
    q[0] = qx + hx * qw + hy * qz - hz * qy;
    q[1] = qy - hx * qz + hy * qw + hz * qx;
    q[2] = qz + hx * qy - hy * qx + hz * qw;
    q[3] = qw - hx * qx - hy * qy - hz * qz;
    const ql = 1 / Math.hypot(q[0], q[1], q[2], q[3]);
    q[0] *= ql; q[1] *= ql; q[2] *= ql; q[3] *= ql;

    this._projectOut();
    this.time += h;
    this._updateSleep(h);
  }

  _gyroscopic(h) {
    // I ω̇ = −ω × (I ω), evaluated in the body frame
    const R = this.R, w = this.omega, I = this.die.inertia, B = this.die.inertiaInv;
    const bx = R[0] * w[0] + R[3] * w[1] + R[6] * w[2];
    const by = R[1] * w[0] + R[4] * w[1] + R[7] * w[2];
    const bz = R[2] * w[0] + R[5] * w[1] + R[8] * w[2];
    const lx = I[0] * bx + I[1] * by + I[2] * bz;
    const ly = I[3] * bx + I[4] * by + I[5] * bz;
    const lz = I[6] * bx + I[7] * by + I[8] * bz;
    const tx = -(by * lz - bz * ly), ty = -(bz * lx - bx * lz), tz = -(bx * ly - by * lx);
    const ax = B[0] * tx + B[1] * ty + B[2] * tz;
    const ay = B[3] * tx + B[4] * ty + B[5] * tz;
    const az = B[6] * tx + B[7] * ty + B[8] * tz;
    w[0] += h * (R[0] * ax + R[1] * ay + R[2] * az);
    w[1] += h * (R[3] * ax + R[4] * ay + R[5] * az);
    w[2] += h * (R[6] * ax + R[7] * ay + R[8] * az);
  }

  _collectContacts(h) {
    const p = this.pos, v = this.vel, w = this.omega, a = this.arms, M = this.Iinv;
    const r = this.radius;
    let n = 0;
    this.onFloor = false;
    for (const plane of this.planes) {
      const nx = plane.n[0], ny = plane.n[1], nz = plane.n[2];
      const base = nx * p[0] + ny * p[1] + nz * p[2] - plane.d - r;
      let planeTouch = false;
      // Corners near this plane, deepest first. The order of the Gauss–Seidel
      // sweep must not depend on how the vertices happen to be numbered,
      // otherwise the die would not be exactly symmetric under its own
      // symmetry group.
      let m = 0;
      for (let i = 0; i < a.length; i += 3) {
        const gap = base + nx * a[i] + ny * a[i + 1] + nz * a[i + 2];
        if (gap > PHYS.margin) continue;
        let k = m++;
        while (k > 0 && this.nearGap[k - 1] > gap) {
          this.nearGap[k] = this.nearGap[k - 1];
          this.nearIdx[k] = this.nearIdx[k - 1];
          k--;
        }
        this.nearGap[k] = gap;
        this.nearIdx[k] = i;
      }
      for (let c = 0; c < m && n < MAX_CONTACTS; c++) {
        const i = this.nearIdx[c];
        const gap = this.nearGap[c];
        // arm from the centre of mass to the contact point on the corner ball
        const rx = a[i] - r * nx, ry = a[i + 1] - r * ny, rz = a[i + 2] - r * nz;
        // contact point velocity u = v + ω × r
        const ux = v[0] + w[1] * rz - w[2] * ry;
        const uy = v[1] + w[2] * rx - w[0] * rz;
        const uz = v[2] + w[0] * ry - w[1] * rx;
        const un = ux * nx + uy * ny + uz * nz;
        let target;
        if (un < -PHYS.restSpeed && gap + un * h < 0) {
          target = -plane.e * un; // Newton restitution
          this.impacts++;
        } else {
          target = gap > 0 ? -gap / h : 0; // just stop at the surface
        }
        if (gap < PHYS.slop * 2) planeTouch = true;
        const o = n * 3;
        this.cN[o] = nx; this.cN[o + 1] = ny; this.cN[o + 2] = nz;
        this.cR[o] = rx; this.cR[o + 1] = ry; this.cR[o + 2] = rz;
        // tangent basis
        let t1x, t1y, t1z;
        if (Math.abs(ny) > 0.9) { t1x = 1; t1y = 0; t1z = 0; } else { t1x = 0; t1y = 1; t1z = 0; }
        const t2x = ny * t1z - nz * t1y, t2y = nz * t1x - nx * t1z, t2z = nx * t1y - ny * t1x;
        const T = this.cT, o6 = n * 6;
        T[o6] = t1x; T[o6 + 1] = t1y; T[o6 + 2] = t1z;
        T[o6 + 3] = t2x; T[o6 + 4] = t2y; T[o6 + 5] = t2z;
        this.cK[o] = 1 / this._invEffMass(rx, ry, rz, nx, ny, nz, M);
        this.cK[o + 1] = 1 / this._invEffMass(rx, ry, rz, t1x, t1y, t1z, M);
        this.cK[o + 2] = 1 / this._invEffMass(rx, ry, rz, t2x, t2y, t2z, M);
        this.cL[o] = this.cL[o + 1] = this.cL[o + 2] = 0;
        this.cTarget[n] = target;
        this.cMu[n] = plane.mu;
        n++;
      }
      if (planeTouch) {
        if (plane.isFloor) this.onFloor = true;
        // drilling friction: damp the spin about the contact normal
        const s = (w[0] * nx + w[1] * ny + w[2] * nz) * Math.min(1, PHYS.spinDrag * h);
        w[0] -= s * nx; w[1] -= s * ny; w[2] -= s * nz;
      }
    }
    this.nContacts = n;
  }

  /** 1/m_eff for an impulse along d applied at arm r:  1/m + d·((I⁻¹(r×d))×r) */
  _invEffMass(rx, ry, rz, dx, dy, dz, M) {
    const cx = ry * dz - rz * dy, cy = rz * dx - rx * dz, cz = rx * dy - ry * dx;
    const ix = M[0] * cx + M[1] * cy + M[2] * cz;
    const iy = M[3] * cx + M[4] * cy + M[5] * cz;
    const iz = M[6] * cx + M[7] * cy + M[8] * cz;
    return this.invMass + dx * (iy * rz - iz * ry) + dy * (iz * rx - ix * rz) + dz * (ix * ry - iy * rx);
  }

  _applyImpulse(rx, ry, rz, jx, jy, jz) {
    const v = this.vel, w = this.omega, M = this.Iinv, im = this.invMass;
    v[0] += jx * im; v[1] += jy * im; v[2] += jz * im;
    const cx = ry * jz - rz * jy, cy = rz * jx - rx * jz, cz = rx * jy - ry * jx;
    w[0] += M[0] * cx + M[1] * cy + M[2] * cz;
    w[1] += M[3] * cx + M[4] * cy + M[5] * cz;
    w[2] += M[6] * cx + M[7] * cy + M[8] * cz;
  }

  _solveContacts() {
    const v = this.vel, w = this.omega;
    const N = this.cN, Rr = this.cR, T = this.cT, K = this.cK, L = this.cL;
    for (let it = 0; it < PHYS.iterations; it++) {
      for (let c = 0; c < this.nContacts; c++) {
        const o = c * 3, o6 = c * 6;
        const nx = N[o], ny = N[o + 1], nz = N[o + 2];
        const rx = Rr[o], ry = Rr[o + 1], rz = Rr[o + 2];
        // normal: non-penetration with restitution, λn ≥ 0
        let ux = v[0] + w[1] * rz - w[2] * ry;
        let uy = v[1] + w[2] * rx - w[0] * rz;
        let uz = v[2] + w[0] * ry - w[1] * rx;
        const un = ux * nx + uy * ny + uz * nz;
        let dl = (this.cTarget[c] - un) * K[o];
        const ln = Math.max(0, L[o] + dl);
        dl = ln - L[o];
        L[o] = ln;
        if (dl !== 0) this._applyImpulse(rx, ry, rz, nx * dl, ny * dl, nz * dl);
        // friction: Coulomb cone |λt| ≤ μ λn
        ux = v[0] + w[1] * rz - w[2] * ry;
        uy = v[1] + w[2] * rx - w[0] * rz;
        uz = v[2] + w[0] * ry - w[1] * rx;
        const t1x = T[o6], t1y = T[o6 + 1], t1z = T[o6 + 2];
        const t2x = T[o6 + 3], t2y = T[o6 + 4], t2z = T[o6 + 5];
        let l1 = L[o + 1] - (ux * t1x + uy * t1y + uz * t1z) * K[o + 1];
        let l2 = L[o + 2] - (ux * t2x + uy * t2y + uz * t2z) * K[o + 2];
        const lim = this.cMu[c] * ln;
        const lt = Math.hypot(l1, l2);
        if (lt > lim) {
          const s = lt > 0 ? lim / lt : 0;
          l1 *= s; l2 *= s;
        }
        const d1 = l1 - L[o + 1], d2 = l2 - L[o + 2];
        L[o + 1] = l1; L[o + 2] = l2;
        if (d1 !== 0 || d2 !== 0) {
          this._applyImpulse(rx, ry, rz, t1x * d1 + t2x * d2, t1y * d1 + t2y * d2, t1z * d1 + t2z * d2);
        }
      }
    }
  }

  /** Remove leftover penetration by translating the die out along each plane normal. */
  _projectOut() {
    const p = this.pos, q = this.quat, c = this.core, r = this.radius;
    const x = q[0], y = q[1], z = q[2], w = q[3];
    const R0 = 1 - 2 * (y * y + z * z), R1 = 2 * (x * y - z * w), R2 = 2 * (x * z + y * w);
    const R3 = 2 * (x * y + z * w), R4 = 1 - 2 * (x * x + z * z), R5 = 2 * (y * z - x * w);
    const R6 = 2 * (x * z - y * w), R7 = 2 * (y * z + x * w), R8 = 1 - 2 * (x * x + y * y);
    for (const plane of this.planes) {
      const nx = plane.n[0], ny = plane.n[1], nz = plane.n[2];
      // rotate the normal into the body frame once instead of every vertex out
      const bx = R0 * nx + R3 * ny + R6 * nz;
      const by = R1 * nx + R4 * ny + R7 * nz;
      const bz = R2 * nx + R5 * ny + R8 * nz;
      let min = Infinity;
      for (let i = 0; i < c.length; i += 3) {
        const s = bx * c[i] + by * c[i + 1] + bz * c[i + 2];
        if (s < min) min = s;
      }
      const gap = nx * p[0] + ny * p[1] + nz * p[2] - plane.d - r + min;
      if (gap < -PHYS.slop) {
        const push = -gap - PHYS.slop;
        p[0] += nx * push; p[1] += ny * push; p[2] += nz * push;
      }
    }
  }

  _updateSleep(h) {
    const v = this.vel, w = this.omega;
    const slow =
      this.onFloor &&
      v[0] * v[0] + v[1] * v[1] + v[2] * v[2] < PHYS.sleepSpeed * PHYS.sleepSpeed &&
      w[0] * w[0] + w[1] * w[1] + w[2] * w[2] < PHYS.sleepSpin * PHYS.sleepSpin;
    if (!slow) {
      this.calm = 0;
      this.stuck = 0;
      return;
    }
    if (flatness(this.die, this.quat) > PHYS.flatCos) {
      this.calm += h;
      if (this.calm >= PHYS.sleepTime) {
        this.asleep = true;
        v.fill(0);
        w.fill(0);
      }
    } else {
      // balanced on an edge or leaning on a wall: not a valid result
      this.stuck += h;
      if (this.stuck >= PHYS.stuckTime) this.nudge();
    }
  }

  /** Knock a cocked die loose with a small random kick. */
  nudge() {
    const rnd = () => this.random() * 2 - 1;
    this.vel[0] += 25 * rnd();
    this.vel[1] += 60 + 30 * this.random();
    this.vel[2] += 25 * rnd();
    this.omega[0] += 12 * rnd();
    this.omega[1] += 12 * rnd();
    this.omega[2] += 12 * rnd();
    this.stuck = 0;
    this.calm = 0;
    this.nudges++;
  }

  /** Run until the die is at rest (or the time limit passes). Returns true if at rest. */
  settle(maxTime = 20) {
    const limit = this.time + maxTime;
    while (!this.asleep && this.time < limit) this.step();
    return this.asleep;
  }

  energy() {
    const v = this.vel, w = this.omega, R = this.R, I = this.die.inertia;
    this._updateRotation();
    const bx = R[0] * w[0] + R[3] * w[1] + R[6] * w[2];
    const by = R[1] * w[0] + R[4] * w[1] + R[7] * w[2];
    const bz = R[2] * w[0] + R[5] * w[1] + R[8] * w[2];
    const rot = 0.5 * (bx * (I[0] * bx + I[1] * by + I[2] * bz) + by * (I[3] * bx + I[4] * by + I[5] * bz) + bz * (I[6] * bx + I[7] * by + I[8] * bz));
    const m = this.die.mass;
    return 0.5 * m * (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) + rot + m * PHYS.g * this.pos[1];
  }
}

// ---- random helpers ---------------------------------------------------------
/** Uniform [0,1) from the platform CSPRNG (falls back to Math.random). */
export function secureRandom() {
  const c = globalThis.crypto;
  if (c && c.getRandomValues) {
    const b = new Uint32Array(2);
    c.getRandomValues(b);
    return (b[0] * 2097152 + (b[1] >>> 11)) / 9007199254740992; // 53 random bits
  }
  return Math.random();
}

/** Unbiased integer in [0, n) by rejection sampling of 32-bit words. */
export function randomInt(n) {
  const c = globalThis.crypto;
  if (!(c && c.getRandomValues)) return Math.floor(Math.random() * n);
  const limit = Math.floor(4294967296 / n) * n;
  const b = new Uint32Array(1);
  do c.getRandomValues(b);
  while (b[0] >= limit);
  return b[0] % n;
}

/** Standard normal sample (Box–Muller). */
export function gaussian(random = secureRandom) {
  let u = 0;
  while (u === 0) u = random();
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * random());
}

/** Uniformly distributed rotation (Shoemake). */
export function randomQuaternion(random = secureRandom) {
  const u1 = random(), u2 = random(), u3 = random();
  const a = Math.sqrt(1 - u1), b = Math.sqrt(u1);
  return [a * Math.sin(2 * Math.PI * u2), a * Math.cos(2 * Math.PI * u2), b * Math.sin(2 * Math.PI * u3), b * Math.cos(2 * Math.PI * u3)];
}
