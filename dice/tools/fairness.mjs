#!/usr/bin/env node
// Fairness evaluation of the "honest simulation" mode.
//
// Runs the very same code the page runs (geometry.js, physics.js, throw.js),
// minus the rendering, and checks how good a random number generator the
// chain  gesture → noisy initial conditions → rigid-body simulation  is.
//
//   node dice/tools/fairness.mjs [--n 20000] [--seed 1] [--dice d6,d20] [--json out.json]
//
// Scenarios
//   natural   chain of rolls with varied synthetic gestures (taps and swipes),
//             every roll starting from the pose the previous one ended in
//   robot     the exact same gesture from the exact same pose every time, so
//             the release noise is the only source of randomness
//   noise     robot with the noise scaled down, to see how much is needed
//   chaos     how often a tiny change of the initial orientation changes the result

import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { cpus } from 'node:os';
import { writeFileSync } from 'node:fs';
import { getDie, DIE_IDS, upFeature, featureResult, restingOrientation, restHeight, qmul, qFromAxisAngle, normalize } from '../js/geometry.js';
import { Simulation, PHYS, gaussian } from '../js/physics.js';
import { Hold, throwConditions, clampToTray, THROW } from '../js/throw.js';

const TRAY = { halfW: 5, halfD: 8 }; // a phone in portrait
const FRAME = 1 / 60;

// ---- seedable generator (xoshiro128**) -------------------------------------
function makeRandom(seed) {
  let s = [seed ^ 0x9e3779b9, (seed * 0x85ebca6b) ^ 0xc2b2ae35, (seed << 13) ^ 0x27d4eb2f, seed ^ 0x165667b1].map((x) => x >>> 0);
  const rotl = (x, k) => ((x << k) | (x >>> (32 - k))) >>> 0;
  const next = () => {
    const r = Math.imul(rotl(Math.imul(s[1], 5) >>> 0, 7), 9) >>> 0;
    const t = (s[1] << 9) >>> 0;
    s[2] ^= s[0]; s[3] ^= s[1]; s[1] ^= s[2]; s[0] ^= s[3];
    s[2] ^= t; s[3] = rotl(s[3], 11);
    s = s.map((x) => x >>> 0);
    return r;
  };
  for (let i = 0; i < 20; i++) next();
  return () => (next() * 2097152 + (next() >>> 11)) / 9007199254740992;
}

// ---- statistics -------------------------------------------------------------
function logGamma(x) {
  const c = [76.18009172947146, -86.50532032941677, 24.01409824083091, -1.231739572450155, 0.1208650973866179e-2, -0.5395239384953e-5];
  let y = x, tmp = x + 5.5;
  tmp -= (x + 0.5) * Math.log(tmp);
  let ser = 1.000000000190015;
  for (const cj of c) ser += cj / ++y;
  return -tmp + Math.log((2.5066282746310005 * ser) / x);
}
/** Upper regularised incomplete gamma Q(a, x). */
function gammaQ(a, x) {
  if (x <= 0) return 1;
  if (x < a + 1) {
    let sum = 1 / a, del = sum, ap = a;
    for (let n = 0; n < 1000; n++) {
      del *= x / ++ap;
      sum += del;
      if (Math.abs(del) < Math.abs(sum) * 1e-14) break;
    }
    return 1 - sum * Math.exp(-x + a * Math.log(x) - logGamma(a));
  }
  let b = x + 1 - a, c = 1e300, d = 1 / b, h = d;
  for (let i = 1; i < 1000; i++) {
    const an = -i * (i - a);
    b += 2;
    d = an * d + b; if (Math.abs(d) < 1e-300) d = 1e-300;
    c = b + an / c; if (Math.abs(c) < 1e-300) c = 1e-300;
    d = 1 / d;
    const del = d * c;
    h *= del;
    if (Math.abs(del - 1) < 1e-14) break;
  }
  return Math.exp(-x + a * Math.log(x) - logGamma(a)) * h;
}
const chiP = (chi2, dof) => gammaQ(dof / 2, chi2 / 2);

// What a perfectly fair die still shows about 95% of the time: the noise correction of the bias
// and of the serial dependence is exact only on average, its standard error is sqrt(2 dof) / n,
// and this is the square root of two standard errors.
const resolution = (dof, n) => Math.pow(8 * dof, 0.25) / Math.sqrt(n);

function uniformity(counts) {
  const k = counts.length;
  const n = counts.reduce((a, b) => a + b, 0);
  const e = n / k;
  let chi2 = 0, maxDev = 0, tv = 0;
  for (const c of counts) {
    chi2 += ((c - e) * (c - e)) / e;
    maxDev = Math.max(maxDev, Math.abs(c - e) / e);
    tv += Math.abs(c - e) / n / 2;
  }
  // entropy in bits relative to the ideal log2 k
  let H = 0;
  for (const c of counts) if (c > 0) H -= (c / n) * Math.log2(c / n);
  // RMS relative deviation of the face probabilities with the sampling noise removed
  const bias = Math.sqrt(Math.max(0, (chi2 - (k - 1)) / n));
  return { n, k, chi2, dof: k - 1, p: chiP(chi2, k - 1), maxDev, tv, bias, resolution: resolution(k - 1, n), tvNoise: Math.sqrt(k / (2 * Math.PI * n)), entropy: H, entropyIdeal: Math.log2(k), minEntropy: -Math.log2(Math.max(...counts) / n) };
}

function independence(table) {
  const k = table.length;
  const row = table.map((r) => r.reduce((a, b) => a + b, 0));
  const col = table[0].map((_, j) => table.reduce((a, r) => a + r[j], 0));
  const n = row.reduce((a, b) => a + b, 0);
  let chi2 = 0;
  for (let i = 0; i < k; i++) for (let j = 0; j < k; j++) {
    const e = (row[i] * col[j]) / n;
    if (e > 0) chi2 += ((table[i][j] - e) * (table[i][j] - e)) / e;
  }
  const dof = (k - 1) * (k - 1);
  // RMS relative deviation of the pair probabilities from independence, sampling noise removed
  const dependence = Math.sqrt(Math.max(0, (chi2 - dof) / n));
  return { n, chi2, dof, p: chiP(chi2, dof), dependence, resolution: resolution(dof, n) };
}

// ---- synthetic gestures -----------------------------------------------------
/** Drive a Hold along a straight finger path, like pointer events at 60 Hz. */
function playGesture(hold, die, g) {
  const frames = Math.max(2, Math.round(g.duration / FRAME));
  const radius = die.radius;
  for (let f = 1; f <= frames; f++) {
    const t = f / frames;
    // the finger accelerates from rest to g.speed at release
    const travel = 0.5 * g.speed * g.duration * t * t;
    const target = clampToTray([g.x + g.dx * travel, g.z + g.dz * travel], TRAY, radius);
    hold.update(FRAME, target);
  }
  return hold.fingerVelocity();
}

function naturalGesture(rnd) {
  const tap = rnd() < 0.12;
  const a = rnd() * 2 * Math.PI;
  return {
    x: (rnd() * 2 - 1) * TRAY.halfW * 0.8,
    z: (rnd() * 2 - 1) * TRAY.halfD * 0.8,
    dx: Math.cos(a),
    dz: Math.sin(a),
    duration: THROW.minHold + 1.1 * rnd() ** 2,
    speed: tap ? 0 : Math.exp(Math.log(45) + 0.6 * gaussian(rnd)),
    tap,
  };
}

const ROBOT = { x: -2, z: 3, dx: 0.857, dz: -0.515, duration: 0.4 };
const ROBOT_SPEEDS = { tap: 0, gentle: 20, normal: 60, strong: 130 };

function startPose(die) {
  // lying in the middle of the tray, highest value up
  const top = die.featureValues.indexOf(Math.max(...die.featureValues));
  return { pos: [0, restHeight(die), 0], quat: restingOrientation(die, top) };
}

function roll(sim, die, pose, gesture, rnd, noiseScale, tweak) {
  const hold = new Hold(pose.pos, pose.quat, die.radius);
  const finger = playGesture(hold, die, gesture);
  const ic = throwConditions(hold, finger, rnd, noiseScale);
  if (tweak) ic.quat = tweak(ic.quat);
  sim.launch(ic.pos, ic.quat, ic.vel, ic.omega);
  const settled = sim.settle(40);
  return { settled, feature: upFeature(die, sim.quat), ic };
}

// ---- jobs -------------------------------------------------------------------
function runJob(job) {
  const die = getDie(job.die);
  const rnd = makeRandom(job.seed);
  const sim = new Simulation(die, TRAY, rnd);
  const k = die.featureDirs.length;
  const values = die.featureDirs.map((_, i) => featureResult(die, i));
  const order = values.map((v, i) => [v, i]).sort((a, b) => a[0] - b[0]).map((x) => x[1]);
  const rank = new Array(k);
  order.forEach((f, i) => (rank[f] = i));
  const counts = new Array(k).fill(0);
  let unsettled = 0, nudged = 0, impacts = 0;
  const times = [];
  const record = (r) => {
    counts[rank[r.feature]]++;
    if (!r.settled) unsettled++;
    if (sim.nudges > 0) nudged++;
    impacts += sim.impacts;
    times.push(sim.time);
  };

  if (job.kind === 'natural') {
    const pairs = Array.from({ length: k }, () => new Array(k).fill(0));
    const tapCounts = new Array(k).fill(0);
    let pose = startPose(die);
    let prev = -1;
    for (let i = 0; i < job.n; i++) {
      const g = naturalGesture(rnd);
      const r = roll(sim, die, pose, g, rnd, 1);
      record(r);
      if (g.tap) tapCounts[rank[r.feature]]++;
      if (prev >= 0) pairs[prev][rank[r.feature]]++;
      prev = rank[r.feature];
      pose = { pos: Array.from(sim.pos), quat: Array.from(sim.quat) };
    }
    times.sort((a, b) => a - b);
    return {
      ...job, labels: order.map((f) => values[f]), counts, uniform: uniformity(counts), serial: independence(pairs), taps: uniformity(tapCounts),
      unsettled, nudged: nudged / job.n, impacts: impacts / job.n,
      time: { median: times[job.n >> 1], p95: times[Math.floor(job.n * 0.95)], max: times[job.n - 1] },
    };
  }

  if (job.kind === 'robot') {
    const pose = startPose(die);
    const g = { ...ROBOT, speed: job.speed };
    for (let i = 0; i < job.n; i++) record(roll(sim, die, pose, g, rnd, job.noise));
    return { ...job, counts, uniform: uniformity(counts), distinct: counts.filter((c) => c > 0).length, unsettled, nudged: nudged / job.n };
  }

  if (job.kind === 'chaos') {
    // pairs of throws whose initial orientations differ by a rotation of angle delta
    let changed = 0;
    let pose = startPose(die);
    for (let i = 0; i < job.n; i++) {
      const g = naturalGesture(rnd);
      const seedA = makeRandom(job.seed * 7919 + i);
      const seedB = makeRandom(job.seed * 7919 + i); // same noise for both throws
      const a = roll(sim, die, pose, g, seedA, 1);
      const axis = normalize([gaussian(rnd), gaussian(rnd), gaussian(rnd)]);
      const dq = qFromAxisAngle(axis, job.delta);
      const b = roll(sim, die, pose, g, seedB, 1, (q) => qmul(dq, q));
      if (a.feature !== b.feature) changed++;
      pose = { pos: Array.from(sim.pos), quat: Array.from(sim.quat) };
    }
    return { ...job, changed: changed / job.n, ideal: 1 - 1 / k };
  }
  throw new Error('unknown job ' + job.kind);
}

// ---- driver -----------------------------------------------------------------
if (!isMainThread) {
  parentPort.on('message', (job) => parentPort.postMessage(runJob(job)));
} else {
  const args = process.argv.slice(2);
  const opt = (name, def) => {
    const i = args.indexOf('--' + name);
    return i >= 0 ? args[i + 1] : def;
  };
  const n = +opt('n', 20000);
  const seed = +opt('seed', 1);
  const dice = opt('dice', DIE_IDS.join(',')).split(',');
  const only = opt('only', 'natural,robot,noise,chaos').split(',');

  const jobs = [];
  let s = seed * 1000;
  for (const die of dice) {
    if (only.includes('natural')) jobs.push({ kind: 'natural', die, n, seed: ++s });
    if (only.includes('robot')) {
      for (const [name, speed] of Object.entries(ROBOT_SPEEDS)) jobs.push({ kind: 'robot', die, n: Math.round(n / 2), seed: ++s, speedName: name, speed, noise: 1 });
    }
    if (only.includes('noise')) {
      for (const noise of [0, 0.01, 0.1, 0.3]) jobs.push({ kind: 'robot', die, n: Math.round(n / 4), seed: ++s, speedName: 'normal', speed: ROBOT_SPEEDS.normal, noise });
    }
    if (only.includes('chaos')) {
      for (const delta of [1e-6, 1e-4, 1e-3, 1e-2, 1e-1]) jobs.push({ kind: 'chaos', die, n: Math.round(n / 10), seed: ++s, delta });
    }
  }

  const results = new Array(jobs.length);
  let next = 0, done = 0;
  const t0 = Date.now();
  await new Promise((resolve) => {
    const threads = Math.min(cpus().length, jobs.length);
    for (let t = 0; t < threads; t++) {
      const w = new Worker(new URL(import.meta.url));
      const feed = () => {
        if (next >= jobs.length) {
          w.terminate();
          if (done === jobs.length) resolve();
          return;
        }
        const i = next++;
        w.once('message', (r) => {
          results[i] = r;
          done++;
          if (process.stderr.isTTY) process.stderr.write(`\r${done}/${jobs.length} jobs`);
          feed();
        });
        w.postMessage(jobs[i]);
      };
      feed();
    }
  });
  process.stderr.write(`\rdone in ${((Date.now() - t0) / 1000).toFixed(0)} s      \n`);

  const f = (x, d = 3) => x.toFixed(d);
  const pf = (p) => (p < 1e-4 ? p.toExponential(1) : p.toFixed(3));
  const pct = (x) => (100 * x).toFixed(2) + '%';
  const out = [];
  out.push(`Parameters: step h = 1/${Math.round(1 / PHYS.h)} s, slow motion ×${THROW.timeScale}, noise σ: angle ${THROW.noise.angle} rad, spin ${THROW.noise.spin} rad/s, speed ${THROW.noise.speed} cm/s + ${THROW.noise.speedRel * 100}%, position ${THROW.noise.pos} cm. Seed ${seed}.`);

  if (only.includes('natural')) {
    out.push('\n## Natural gestures (chain of rolls, varied taps and swipes)\n');
    out.push('Bias b: the RMS relative deviation of the face probabilities from 1/k. Serial dependence c: the RMS relative deviation of the probabilities of pairs of consecutive results from independence. Both have the sampling noise removed; ε is what a perfectly fair die still shows about 95% of the time. These three columns are what the in-app help quotes.\n');
    out.push('| die | rolls | bias b (ε) | serial dependence c (ε) | χ² (dof) | p | max face deviation (sampling σ) | entropy, bits (ideal) | serial independence p | taps only p | cocked & nudged | settle time, displayed s (median / p95) |');
    out.push('|---|---|---|---|---|---|---|---|---|---|---|---|');
    for (const r of results.filter((r) => r.kind === 'natural')) {
      const u = r.uniform;
      out.push(`| ${r.die} | ${u.n} | ${pct(u.bias)} (${pct(u.resolution)}) | ${pct(r.serial.dependence)} (${pct(r.serial.resolution)}) | ${f(u.chi2, 1)} (${u.dof}) | ${pf(u.p)} | ${pct(u.maxDev)} (${pct(Math.sqrt((u.k - 1) / u.n))}) | ${f(u.entropy, 4)} (${f(u.entropyIdeal, 4)}) | ${pf(r.serial.p)} | ${pf(r.taps.p)} (n=${r.taps.n}) | ${pct(r.nudged)} | ${f(r.time.median / THROW.timeScale, 1)} / ${f(r.time.p95 / THROW.timeScale, 1)} |`);
    }
    out.push('\nCounts per face value:\n');
    for (const r of results.filter((r) => r.kind === 'natural')) out.push(`- ${r.die}: ${r.labels.map((l, i) => `${l}→${r.counts[i]}`).join(', ')}${r.unsettled ? ` (unsettled: ${r.unsettled})` : ''}`);
  }
  if (only.includes('robot')) {
    out.push('\n## Robot: identical gesture from an identical pose, only the release noise differs\n');
    out.push('p-value of the χ² uniformity test and bias: the RMS relative deviation of the face probabilities from 1/k, sampling noise removed (0% = none detectable).\n');
    out.push('| die | ' + Object.keys(ROBOT_SPEEDS).map((k) => `${k} (${ROBOT_SPEEDS[k]} cm/s)`).join(' | ') + ' |');
    out.push('|---|' + Object.keys(ROBOT_SPEEDS).map(() => '---|').join(''));
    for (const die of dice) {
      const row = Object.keys(ROBOT_SPEEDS).map((name) => {
        const r = results.find((r) => r.kind === 'robot' && r.die === die && r.speedName === name && r.noise === 1);
        return `p=${pf(r.uniform.p)}, bias ${pct(r.uniform.bias)}`;
      });
      out.push(`| ${die} | ${row.join(' | ')} |`);
    }
  }
  if (only.includes('noise')) {
    out.push('\n## How much noise is needed (robot, normal swipe)\n');
    out.push('Bias (as above) and number of distinct outcomes, by noise scale (1 = the noise the page uses).\n');
    out.push('| die | no noise | ×0.01 | ×0.1 | ×0.3 |');
    out.push('|---|---|---|---|---|');
    for (const die of dice) {
      const row = [0, 0.01, 0.1, 0.3].map((noise) => {
        const r = results.find((r) => r.kind === 'robot' && r.die === die && r.noise === noise);
        return `bias ${pct(r.uniform.bias)}, ${r.distinct} of ${r.uniform.k}`;
      });
      out.push(`| ${die} | ${row.join(' | ')} |`);
    }
  }
  if (only.includes('chaos')) {
    out.push('\n## Sensitivity: share of throws whose result changes when the initial orientation is turned by δ\n');
    out.push('| die | δ = 1e-6 rad | 1e-4 | 1e-3 | 1e-2 | 1e-1 | independent results would give |');
    out.push('|---|---|---|---|---|---|---|');
    for (const die of dice) {
      const rs = results.filter((r) => r.kind === 'chaos' && r.die === die);
      out.push(`| ${die} | ${rs.map((r) => pct(r.changed)).join(' | ')} | ${pct(rs[0].ideal)} |`);
    }
  }
  console.log(out.join('\n'));
  const json = opt('json', null);
  if (json) writeFileSync(json, JSON.stringify(results, null, 1));
}
