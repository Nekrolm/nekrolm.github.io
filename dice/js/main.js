// Application: wires the UI, the two roll modes and the render loop together.

import { getDie, DIE_IDS, upFeature, featureResult, symmetryMapping, restingOrientation, restHeight, qmul, qslerp } from './geometry.js';
import { Simulation, PHYS, randomInt, secureRandom } from './physics.js';
import { Hold, throwConditions, hopConditions, clampToTray, THROW } from './throw.js';
import { View, SKINS } from './render.js';
import { t, initLang, getLang, setLang, applyI18n } from './i18n.js';
import { renderHelp } from './help.js';

const $ = (id) => document.getElementById(id);
const store = {
  get(key, fallback) {
    try {
      return localStorage.getItem('dice.' + key) ?? fallback;
    } catch {
      return fallback;
    }
  },
  set(key, value) {
    try {
      localStorage.setItem('dice.' + key, value);
    } catch {
      /* private mode: just do not remember */
    }
  },
};

const DIE_ICONS = {
  d4: 'M12 3 22 20H2Z',
  d6: 'M4 4h16v16H4Z',
  d8: 'M12 2 21 12 12 22 3 12Z',
  d10: 'M12 2 21 11 12 22 3 11ZM3 11l9 3 9-3',
  d100: 'M12 2 21 11 12 22 3 11ZM3 11l9 3 9-3',
  d12: 'M12 2 21.5 8.9 17.9 20.1H6.1L2.5 8.9Z',
  d20: 'M12 2 20.7 7v10L12 22 3.3 17V7ZM12 7l5 8.5H7Z',
};
const dieName = (id) => (id === 'd100' ? 'd%' : id);

const IDENTITY = [0, 0, 0, 1];
const CLASSIC_MAX_TIME = 1.9; // simulated seconds a pre-computed roll may last
const CLASSIC_BLEND = 0.1; // simulated seconds over which the die is re-oriented in the air
const CLASSIC_SPEED = 0.45; // classic rolls play a little faster than the physics mode

const state = {
  mode: store.get('mode', 'classic') === 'physics' ? 'physics' : 'classic',
  dieId: DIE_IDS.includes(store.get('die')) ? store.get('die') : 'd20',
  skin: SKINS.some((s) => s.id === store.get('skin')) ? store.get('skin') : SKINS[0].id,
  phase: 'idle', // idle | held | rolling | replay
  history: [],
  rolled: { classic: false, physics: false },
};

let view;
let die;
let sim;
let hold = null;
let holdPointer = null;
let holdTarget = [0, 0];
let holdFinger = [0, 0];
let releaseQueued = false;
let replay = null;
let accumulator = 0;
let dirty = true;
let lastFrame = 0;

// ---- result display ---------------------------------------------------------
function showPending() {
  $('result').className = 'pending';
  $('resultNote').textContent = '';
}

function showResult(value) {
  const el = $('result');
  const shown = die.id === 'd100' && value === 0 ? '00' : String(value);
  $('resultValue').textContent = shown;
  let cls = 'pop';
  let note = '';
  if (die.id === 'd20' && value === 20) {
    cls += ' crit';
    note = t('nat20');
  } else if (die.id === 'd20' && value === 1) {
    cls += ' fumble';
    note = t('nat1');
  }
  $('resultNote').textContent = note;
  el.className = '';
  void el.offsetWidth; // restart the animation
  el.className = cls;
  el.setAttribute('aria-label', t('result', dieName(die.id), shown));

  state.history.unshift({ die: dieName(die.id), value: shown });
  state.history.length = Math.min(state.history.length, 14);
  $('history').replaceChildren(
    ...state.history.map((h) => {
      const li = document.createElement('li');
      li.append(h.die + ' ');
      const b = document.createElement('b');
      b.textContent = h.value;
      li.append(b);
      return li;
    }),
  );
}

function setPhase(phase) {
  state.phase = phase;
  document.body.dataset.phase = phase;
}

function updateHint() {
  const hint = $('hint');
  hint.textContent = t(state.mode === 'classic' ? 'hintClassic' : 'hintPhysics');
  hint.classList.toggle('gone', state.rolled[state.mode]);
}

// ---- die management ---------------------------------------------------------
function currentPose() {
  if (state.phase === 'held') return { pos: hold.pos, quat: hold.quat };
  if (state.phase === 'replay') return replayPose();
  return { pos: Array.from(sim.pos), quat: Array.from(sim.quat) };
}

function placeAtRest() {
  const top = die.featureValues.indexOf(Math.max(...die.featureValues));
  sim.rest([0, restHeight(die), 0], restingOrientation(die, top));
  hold = null;
  replay = null;
  setPhase('idle');
  dirty = true;
}

function selectDie(id) {
  state.dieId = id;
  store.set('die', id);
  die = getDie(id);
  sim.setDie(die);
  view.setDie(die);
  placeAtRest();
  $('resultValue').textContent = '';
  $('resultNote').textContent = '';
  $('result').className = '';
  for (const b of $('dice').children) b.setAttribute('aria-checked', String(b.dataset.die === id));
}

function selectSkin(id) {
  state.skin = id;
  store.set('skin', id);
  view.setSkin(id);
  for (const b of $('skins').children) b.setAttribute('aria-checked', String(b.dataset.skin === id));
  dirty = true;
}

function selectMode(mode) {
  if (state.phase === 'held' || state.phase === 'replay' || state.phase === 'rolling') settleNow();
  state.mode = mode;
  store.set('mode', mode);
  document.body.dataset.mode = mode;
  for (const b of document.querySelectorAll('.segmented button')) b.setAttribute('aria-pressed', String(b.dataset.mode === mode));
  $('helpButton').hidden = mode !== 'physics';
  updateHint();
}

/** Abort whatever is in flight and leave the die lying where it would be. */
function settleNow() {
  if (state.phase === 'held') {
    sim.launch(hold.pos, hold.quat, [0, 0, 0], [0, 0, 0]);
    hold = null;
  } else if (state.phase === 'replay') {
    sim.rest(replay.endPos, replay.endQuat);
    replay = null;
  }
  sim.settle(10);
  if (!sim.asleep) placeAtRest();
  setPhase('idle');
  dirty = true;
}

// ---- classic mode: RNG first, animation second ------------------------------
function rollClassic() {
  if (state.phase === 'replay') return;
  if (state.phase !== 'idle') settleNow();
  // 1. the result comes from the random number generator, nothing else
  const target = randomInt(die.featureDirs.length);

  // 2. simulate a hop from the current pose and see which face it would show
  const startPos = Array.from(sim.pos);
  const startQuat = Array.from(sim.quat);
  const maxSteps = Math.ceil(CLASSIC_MAX_TIME / PHYS.h);
  const track = new Float32Array((maxSteps + 1) * 7);
  let steps = 0;
  for (let attempt = 0; attempt < 60; attempt++) {
    const { vel, omega } = hopConditions(startPos, sim.tray, secureRandom);
    sim.launch(startPos, startQuat, vel, omega);
    steps = 0;
    while (!sim.asleep && steps < maxSteps) {
      track.set(sim.pos, steps * 7);
      track.set(sim.quat, steps * 7 + 3);
      sim.step();
      steps++;
    }
    track.set(sim.pos, steps * 7);
    track.set(sim.quat, steps * 7 + 3);
    if (sim.asleep && sim.nudges === 0) break;
  }
  if (!sim.asleep) sim.settle(20);
  const landed = upFeature(die, sim.quat);

  // 3. the die is symmetric: turning it by a symmetry rotation changes which
  //    number is where but not the shape, so the same motion shows the target
  const g = symmetryMapping(die, target, landed);
  const endQuat = qmul(Array.from(sim.quat), g);
  if (upFeature(die, endQuat) !== target) console.error('classic roll: animation does not match the rolled value');
  replay = { track, steps, time: 0, g, target, endPos: Array.from(sim.pos), endQuat };
  setPhase('replay');
  showPending();
  markRolled();
}

function replayPose() {
  const f = Math.min(replay.steps, replay.time / PHYS.h);
  const i = Math.min(replay.steps - 1, Math.floor(f));
  const a = Math.max(0, i) * 7;
  const b = Math.min(replay.steps, Math.max(0, i) + 1) * 7;
  const k = f - Math.max(0, i);
  const tr = replay.track;
  const pos = [tr[a] + (tr[b] - tr[a]) * k, tr[a + 1] + (tr[b + 1] - tr[a + 1]) * k, tr[a + 2] + (tr[b + 2] - tr[a + 2]) * k];
  const q = qslerp([tr[a + 3], tr[a + 4], tr[a + 5], tr[a + 6]], [tr[b + 3], tr[b + 4], tr[b + 5], tr[b + 6]], k);
  // ease the symmetry rotation in while the die is still in the air
  const s = Math.min(1, replay.time / CLASSIC_BLEND);
  const ease = s * s * (3 - 2 * s);
  return { pos, quat: qmul(q, qslerp(IDENTITY, replay.g, ease)) };
}

function finishReplay() {
  const { endPos, endQuat, target } = replay;
  replay = null;
  sim.rest(endPos, endQuat);
  setPhase('idle');
  showResult(featureResult(die, target));
}

// ---- physics mode: gesture in, result out -----------------------------------
function fingerOnPlane(e) {
  // a fingertip hides what is under it, so on touch screens hold the die a bit above
  const lift = e.pointerType === 'touch' ? 44 : 0;
  return view.pick(e.clientX, e.clientY - lift, THROW.holdHeight);
}

function grab(e) {
  const p = fingerOnPlane(e);
  if (!p) return;
  const pose = currentPose();
  hold = new Hold(Array.from(pose.pos), Array.from(pose.quat), die.radius);
  holdPointer = e.pointerId;
  holdFinger = p;
  holdTarget = clampToTray(p, sim.tray, die.radius);
  releaseQueued = false;
  replay = null;
  setPhase('held');
  showPending();
  markRolled();
  try {
    view.canvas.setPointerCapture(e.pointerId);
  } catch {
    /* synthetic events have no capturable pointer */
  }
}

function drag(e) {
  if (state.phase !== 'held' || e.pointerId !== holdPointer) return;
  const p = fingerOnPlane(e);
  if (!p) return;
  holdFinger = p;
  holdTarget = clampToTray(p, sim.tray, die.radius);
}

function letGo(e) {
  if (state.phase !== 'held' || e.pointerId !== holdPointer) return;
  releaseQueued = true; // the frame loop releases once the die has been lifted
}

function release(finger) {
  const ic = throwConditions(hold, finger, secureRandom);
  sim.launch(ic.pos, ic.quat, ic.vel, ic.omega);
  hold = null;
  accumulator = 0;
  setPhase('rolling');
  markRolled();
}

/** Keyboard throw: a swipe of random direction and strength from the middle of the tray. */
function throwFromKeyboard() {
  if (state.phase === 'held') return;
  const pose = currentPose();
  hold = new Hold(Array.from(pose.pos), Array.from(pose.quat), die.radius);
  hold.pos[1] = THROW.holdHeight;
  const a = secureRandom() * 2 * Math.PI;
  const speed = 30 + 50 * secureRandom();
  showPending();
  release([speed * Math.cos(a), speed * Math.sin(a)]);
}

function markRolled() {
  if (!state.rolled[state.mode]) {
    state.rolled[state.mode] = true;
    updateHint();
  }
}

// ---- frame loop -------------------------------------------------------------
function frame(now) {
  requestAnimationFrame(frame);
  const dt = Math.min(0.05, Math.max(0.001, (now - lastFrame) / 1000));
  lastFrame = now;

  if (state.phase === 'held') {
    hold.update(dt, holdTarget, holdFinger);
    if (releaseQueued && hold.time >= THROW.minHold) release(hold.fingerVelocity());
    dirty = true;
  } else if (state.phase === 'rolling') {
    accumulator += dt * THROW.timeScale;
    while (accumulator >= PHYS.h && !sim.asleep) {
      sim.step();
      accumulator -= PHYS.h;
    }
    if (sim.asleep) {
      setPhase('idle');
      showResult(featureResult(die, upFeature(die, sim.quat)));
    }
    dirty = true;
  } else if (state.phase === 'replay') {
    replay.time += dt * CLASSIC_SPEED;
    if (replay.time >= replay.steps * PHYS.h) finishReplay();
    dirty = true;
  }

  if (dirty) {
    const pose = currentPose();
    view.setPose(pose.pos, pose.quat);
    view.render();
    dirty = false;
  }
}

// ---- setup ------------------------------------------------------------------
function buildControls() {
  for (const id of DIE_IDS) {
    const b = document.createElement('button');
    b.type = 'button';
    b.dataset.die = id;
    b.setAttribute('role', 'radio');
    b.innerHTML = `<svg viewBox="0 0 24 24" aria-hidden="true"><path d="${DIE_ICONS[id]}"/></svg>`;
    b.append(dieName(id));
    b.addEventListener('click', () => selectDie(id));
    $('dice').append(b);
  }
  for (const s of SKINS) {
    const b = document.createElement('button');
    b.type = 'button';
    b.dataset.skin = s.id;
    b.dataset.i18nLabel = 'skin.' + s.id;
    b.setAttribute('role', 'radio');
    const dot = document.createElement('span');
    dot.style.background = `radial-gradient(circle at 35% 30%, ${s.b}, ${s.a} 75%)`;
    b.append(dot);
    b.addEventListener('click', () => selectSkin(s.id));
    $('skins').append(b);
  }
  for (const b of document.querySelectorAll('.segmented button')) b.addEventListener('click', () => selectMode(b.dataset.mode));
  $('rollButton').addEventListener('click', rollClassic);

  const canvas = $('scene');
  canvas.addEventListener('pointerdown', (e) => {
    if (e.button !== 0) return;
    if (state.mode === 'classic') rollClassic();
    else if (state.phase !== 'held') grab(e);
    e.preventDefault();
  });
  canvas.addEventListener('pointermove', drag);
  canvas.addEventListener('pointerup', letGo);
  canvas.addEventListener('pointercancel', letGo);
  canvas.addEventListener('lostpointercapture', letGo);
  canvas.addEventListener('contextmenu', (e) => e.preventDefault());

  window.addEventListener('keydown', (e) => {
    if (e.code !== 'Space' && e.code !== 'Enter') return;
    if (e.repeat || $('helpDialog').open) return;
    if (e.target instanceof HTMLElement && e.target.closest('button, a')) return;
    e.preventDefault();
    if (state.mode === 'classic') rollClassic();
    else throwFromKeyboard();
  });

  $('langButton').addEventListener('click', () => {
    setLang(getLang() === 'ru' ? 'en' : 'ru');
    store.set('lang', getLang());
    refreshLanguage();
  });

  const dialog = $('helpDialog');
  $('helpButton').addEventListener('click', async () => {
    dialog.showModal();
    const narrow = window.innerWidth < 600;
    const key = getLang() + (narrow ? '-narrow' : '-wide');
    if (dialog.dataset.rendered !== key) {
      await renderHelp($('helpBody'), getLang(), narrow);
      dialog.dataset.rendered = key;
      $('helpBody').scrollTop = 0;
    }
  });
  $('helpClose').addEventListener('click', () => dialog.close());
  dialog.addEventListener('click', (e) => {
    if (e.target === dialog) dialog.close(); // click on the backdrop
  });
}

function refreshLanguage() {
  applyI18n();
  document.title = t('title');
  $('langButton').textContent = getLang() === 'ru' ? 'RU' : 'EN'; // shows the current language
  updateHint();
}

function resize() {
  const stage = $('stage');
  const w = stage.clientWidth;
  const h = stage.clientHeight;
  if (w < 2 || h < 2) return;
  const tray = view.layout(w, h);
  sim.setTray(tray);
  // keep a resting die inside the new walls
  const mx = tray.halfW - die.radius;
  const mz = tray.halfD - die.radius;
  if (sim.asleep && (Math.abs(sim.pos[0]) > mx || Math.abs(sim.pos[2]) > mz)) {
    sim.pos[0] = Math.max(-mx, Math.min(mx, sim.pos[0]));
    sim.pos[2] = Math.max(-mz, Math.min(mz, sim.pos[2]));
  }
  dirty = true;
}

async function start() {
  initLang(store.get('lang'));
  buildControls();
  refreshLanguage();
  try {
    view = new View($('scene'));
  } catch (err) {
    console.error(err);
    $('fatal').hidden = false;
    $('fatal').textContent = t('noWebgl');
    return;
  }
  // the numerals are drawn with the display font, so wait for it (but not forever)
  await Promise.race([document.fonts.load('700 64px Cinzel').catch(() => {}), new Promise((r) => setTimeout(r, 2500))]);
  const dice = DIE_IDS.map(getDie);
  view.setDice(dice);
  die = getDie(state.dieId);
  sim = new Simulation(die, view.tray, secureRandom);
  selectDie(state.dieId);
  selectSkin(state.skin);
  selectMode(state.mode);
  resize();
  new ResizeObserver(resize).observe($('stage'));
  lastFrame = performance.now();
  requestAnimationFrame(frame);
}

start();
