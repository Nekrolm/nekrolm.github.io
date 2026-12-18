// Turning user input into initial conditions for the simulation.
//
// Pure math shared by the page and by the node fairness test, so that the
// test exercises exactly the pipeline a real swipe goes through:
//
//   gesture ──(deterministic)──▶ pose and finger velocity at release
//           ──(+ Gaussian noise)──▶ x₀, q₀, v₀, ω₀ ──▶ Simulation
//
// "Displayed" time is what the viewer sees; the simulation runs in slow
// motion, THROW.timeScale simulated seconds per displayed second.

import { qmul, qnormalize, cross } from './geometry.js';
import { gaussian, secureRandom } from './physics.js';

export const THROW = {
  timeScale: 0.33, // simulated seconds per displayed second
  holdHeight: 8, // cm above the felt while the die is held
  minHold: 0.22, // s (displayed), a quicker tap still lifts the die this long
  follow: 18, // 1/s, how tightly the held die follows the finger
  holdSpin: 5.5, // rad/s (displayed) idle tumble of a held die
  holdRoll: 0.35, // share of rolling-without-slipping spin while dragged
  maxSpeed: 300, // cm/s, cap on the throw speed
  drop: 25, // cm/s, downward speed given at release
  roll: 0.22, // share of rolling-without-slipping spin given at release
  keepSpin: 1, // share of the held tumble kept at release
  noise: {
    speedRel: 0.08, // relative σ of the speed
    speed: 10, // cm/s, σ per velocity component
    spin: 10, // rad/s, σ per angular velocity component
    angle: 0.25, // rad, σ of the orientation perturbation per axis
    pos: 0.15, // cm, σ per position component
  },
  // classic mode: the die hops up from where it lies
  hop: { up: [110, 130], aim: 0.5, spread: 22, spin: 20, minSpin: 16 },
};

/** Classic mode: how the pre-computed hop is made and played back. */
export const CLASSIC = {
  maxTime: 1.9, // simulated seconds a pre-computed roll may last
  attempts: 60, // hops tried before giving up on a clean one
  blend: 0.1, // simulated seconds over which the die is re-oriented in the air
  timeScale: 0.45, // simulated seconds per displayed second, a little faster than the physics mode
  aimArea: 0.35, // the hop aims at a random point within this share of the tray half-extents
};

/** Keep the finger target far enough from the walls for the die to fit. */
export function clampToTray(target, tray, radius) {
  const mx = Math.max(0, tray.halfW - radius - 0.1);
  const mz = Math.max(0, tray.halfD - radius - 0.1);
  return [Math.max(-mx, Math.min(mx, target[0])), Math.max(-mz, Math.min(mz, target[1]))];
}

/** Rotate quaternion q by rotation vector w·dt (world frame). */
export function integrateQuat(q, w, dt) {
  const a = Math.hypot(w[0], w[1], w[2]) * dt;
  if (a < 1e-12) return q;
  const s = Math.sin(a / 2) / (a / dt);
  return qnormalize(qmul([w[0] * s, w[1] * s, w[2] * s, Math.cos(a / 2)], q));
}

/**
 * Kinematics of a die held under the finger. Deterministic: the pose at
 * release is a function of the starting pose and the finger path only.
 */
export class Hold {
  /**
   * @param {number[]} pos   die centre when grabbed
   * @param {number[]} quat  die orientation when grabbed
   * @param {number} radius  circumscribed radius of the die
   */
  constructor(pos, quat, radius) {
    this.pos = pos.slice();
    this.quat = quat.slice();
    this.radius = radius;
    this.time = 0;
    this.vel = [0, 0, 0]; // displayed velocity of the die
    this.omega = [0, 0, 0]; // displayed angular velocity of the die
    this.samples = []; // finger positions on the hold plane: [t, x, z]
  }

  /**
   * @param {number} dt      displayed seconds since the last update
   * @param {number[]} target where the die should go on the hold plane [x, z]
   * @param {number[]} finger actual finger position, if it differs (it may leave the tray)
   */
  update(dt, target, finger = target) {
    this.time += dt;
    this.samples.push([this.time, finger[0], finger[1]]);
    while (this.samples.length > 2 && this.time - this.samples[0][0] > 0.25) this.samples.shift();
    const k = 1 - Math.exp(-THROW.follow * dt);
    const goal = [target[0], THROW.holdHeight, target[1]];
    for (let i = 0; i < 3; i++) {
      const d = (goal[i] - this.pos[i]) * k;
      this.vel[i] = d / dt;
      this.pos[i] += d;
    }
    // idle tumble about a slowly precessing axis, plus rolling with the drag
    const t = this.time;
    const axis = [Math.cos(1.3 * t), 0.45, Math.sin(1.3 * t)];
    const al = Math.hypot(...axis);
    const roll = cross([0, 1, 0], this.vel);
    const c = THROW.holdRoll / this.radius;
    const w = [
      (THROW.holdSpin * axis[0]) / al + c * roll[0],
      (THROW.holdSpin * axis[1]) / al + c * roll[1],
      (THROW.holdSpin * axis[2]) / al + c * roll[2],
    ];
    this.omega = w; // displayed rad/s
    this.quat = integrateQuat(this.quat, w, dt);
  }

  /** Finger velocity [vx, vz] (displayed cm/s) over the last ~90 ms. */
  fingerVelocity() {
    const s = this.samples;
    if (s.length < 2) return [0, 0];
    const last = s[s.length - 1];
    let first = s[0];
    for (let i = s.length - 2; i >= 0; i--) {
      first = s[i];
      if (last[0] - s[i][0] >= 0.09) break;
    }
    const dt = last[0] - first[0];
    if (dt < 1e-3) return [0, 0];
    return [(last[1] - first[1]) / dt, (last[2] - first[2]) / dt];
  }
}

/**
 * Initial conditions of a throw.
 * @param {{pos:number[], quat:number[], radius:number}} hold  pose at release
 * @param {number[]} finger  finger velocity [vx, vz], displayed cm/s
 * @param {() => number} random uniform [0,1) source
 * @param {number} noiseScale 1 = nominal noise, 0 = fully deterministic
 */
export function throwConditions(hold, finger, random = secureRandom, noiseScale = 1) {
  const nz = THROW.noise;
  const g = () => (noiseScale === 0 ? 0 : noiseScale * gaussian(random));
  // finger speed is measured on the screen, i.e. in slow motion
  let vx = finger[0] / THROW.timeScale;
  let vz = finger[1] / THROW.timeScale;
  const speed = Math.hypot(vx, vz);
  if (speed > THROW.maxSpeed) {
    vx *= THROW.maxSpeed / speed;
    vz *= THROW.maxSpeed / speed;
  }
  const gain = 1 + nz.speedRel * g();
  const vel = [vx * gain + nz.speed * g(), -THROW.drop + nz.speed * g(), vz * gain + nz.speed * g()];
  // spin as if the die had started to roll in the throw direction
  const roll = cross([0, 1, 0], vel);
  const c = THROW.roll / hold.radius;
  // … on top of the tumble it already had in the hand
  const hw = hold.omega || [0, 0, 0];
  const k = THROW.keepSpin / THROW.timeScale;
  const omega = [
    k * hw[0] + c * roll[0] + nz.spin * g(),
    k * hw[1] + c * roll[1] + nz.spin * g(),
    k * hw[2] + c * roll[2] + nz.spin * g(),
  ];
  const quat = integrateQuat(hold.quat, [nz.angle * g(), nz.angle * g(), nz.angle * g()], 1);
  const pos = [hold.pos[0] + nz.pos * g(), hold.pos[1] + nz.pos * g(), hold.pos[2] + nz.pos * g()];
  return { pos, quat, vel, omega };
}

/**
 * Classic mode: velocities that make a resting die hop up, tumble and land
 * somewhere around the middle of the tray.
 */
export function hopConditions(pos, tray, random = secureRandom) {
  const hp = THROW.hop;
  const up = hp.up[0] + (hp.up[1] - hp.up[0]) * random();
  const aimX = (random() * 2 - 1) * tray.halfW * CLASSIC.aimArea;
  const aimZ = (random() * 2 - 1) * tray.halfD * CLASSIC.aimArea;
  const vel = [
    (aimX - pos[0]) / hp.aim + hp.spread * gaussian(random),
    up,
    (aimZ - pos[2]) / hp.aim + hp.spread * gaussian(random),
  ];
  let omega;
  do {
    omega = [hp.spin * gaussian(random), hp.spin * gaussian(random), hp.spin * gaussian(random)];
  } while (Math.hypot(...omega) < hp.minSpin);
  return { vel, omega };
}
