// The "?" sheets: what each mode does and with which equations.
// Parameter values are read from the code, so the text cannot drift from it.

import { PHYS } from './physics.js';
import { THROW, CLASSIC } from './throw.js';
import { getDie, DIE_IDS } from './geometry.js';

// ---- equations (TeX) --------------------------------------------------------
// An array is a row of formulas: side by side on a wide screen, stacked on a phone.
const EQ = {
  kinematics: [
    String.raw`\dot{\mathbf{x}} = \mathbf{v}`,
    String.raw`\dot{q} = \tfrac12\,(\boldsymbol{\omega},\,0)\otimes q`,
  ],
  newton: String.raw`m\,\dot{\mathbf{v}} = m\,\mathbf{g} \;-\; c_v\,m\,\mathbf{v} \;+\; \sum_j \mathbf{f}_j`,
  euler: String.raw`\mathbf{I}\,\dot{\boldsymbol{\omega}} = -\,\boldsymbol{\omega}\times\mathbf{I}\,\boldsymbol{\omega} \;-\; c_\omega\,\mathbf{I}\,\boldsymbol{\omega} \;+\; \sum_j \mathbf{r}_j\times\mathbf{f}_j`,
  inertia: [
    String.raw`\mathbf{I} = R(q)\,\mathbf{I}_0\,R(q)^{\mathsf T}`,
    String.raw`\mathbf{I}_0 = \rho\int_{V}\bigl(\lVert\mathbf{p}\rVert^2\,\mathbf{1} - \mathbf{p}\,\mathbf{p}^{\mathsf T}\bigr)\,dV`,
  ],
  gap: [
    String.raw`\varphi_j = \mathbf{n}\cdot\bigl(\mathbf{x} + R(q)\,\mathbf{c}_j\bigr) - d - r \;\ge\; 0`,
    String.raw`\mathbf{r}_j = R(q)\,\mathbf{c}_j - r\,\mathbf{n}`,
  ],
  contactVel: [
    String.raw`\mathbf{u}_j = \mathbf{v} + \boldsymbol{\omega}\times\mathbf{r}_j`,
    String.raw`u_n = \mathbf{n}\cdot\mathbf{u}_j`,
    String.raw`\mathbf{u}_t = \mathbf{u}_j - u_n\,\mathbf{n}`,
  ],
  signorini: String.raw`0 \;\le\; \varphi_j \;\perp\; \lambda_n \;\ge\; 0`,
  restitution: String.raw`u_n^{+} = \begin{cases} -\,e\,u_n^{-}, & u_n^{-} < -v_{\mathrm{rest}} \\[2pt] 0, & \text{@otherwise@} \end{cases}`,
  coulomb: [
    String.raw`\lVert\boldsymbol{\lambda}_t\rVert \le \mu\,\lambda_n`,
    String.raw`\boldsymbol{\lambda}_t = -\,\mu\,\lambda_n\,\frac{\mathbf{u}_t}{\lVert\mathbf{u}_t\rVert} \;\;\text{@sliding@}`,
  ],
  impulse: [
    String.raw`\mathbf{v}^{+} = \mathbf{v} + \tfrac{1}{m}\,\mathbf{J}`,
    String.raw`\boldsymbol{\omega}^{+} = \boldsymbol{\omega} + \mathbf{I}^{-1}\,(\mathbf{r}_j\times\mathbf{J})`,
    String.raw`\mathbf{J} = \lambda_n\,\mathbf{n} + \boldsymbol{\lambda}_t`,
  ],
  normalImpulse: [
    String.raw`\Delta\lambda_n = \frac{u_n^{+} - u_n}{\dfrac{1}{m} + \mathbf{n}\cdot\Bigl[\bigl(\mathbf{I}^{-1}(\mathbf{r}_j\times\mathbf{n})\bigr)\times\mathbf{r}_j\Bigr]}`,
    String.raw`\lambda_n \leftarrow \max(0,\;\lambda_n + \Delta\lambda_n)`,
  ],
  drilling: [
    String.raw`\dot{\omega}_n = -\,c_s\,\omega_n`,
    String.raw`\omega_n = \boldsymbol{\omega}\cdot\mathbf{n}`,
  ],
  scheme: String.raw`\begin{aligned}
    \mathbf{v} &\leftarrow (1 - c_v h)\,(\mathbf{v} + h\,\mathbf{g}) \\
    \boldsymbol{\omega} &\leftarrow (1 - c_\omega h)\,\boldsymbol{\omega} \;-\; h\,\mathbf{I}^{-1}\,(\boldsymbol{\omega}\times\mathbf{I}\,\boldsymbol{\omega}) \\
    (\mathbf{v},\,\boldsymbol{\omega}) &\leftarrow \text{@impulses@ (}N\text{ @sweeps@)} \\
    \mathbf{x} &\leftarrow \mathbf{x} + h\,\mathbf{v} \\
    q &\leftarrow \operatorname{normalize}\!\bigl(q + \tfrac{h}{2}\,(\boldsymbol{\omega},\,0)\otimes q\bigr)
  \end{aligned}`,
  initial: String.raw`\begin{aligned}
    \mathbf{v}_0 &= (1+\varepsilon)\,\frac{\mathbf{v}_f}{\tau} \;-\; v_{\downarrow}\,\hat{\mathbf{y}} \;+\; \boldsymbol{\xi}_v \\
    \boldsymbol{\omega}_0 &= \frac{\boldsymbol{\omega}_h}{\tau} \;+\; \frac{\kappa}{R}\;\hat{\mathbf{y}}\times\mathbf{v}_0 \;+\; \boldsymbol{\xi}_\omega \\
    q_0 &= \exp\!\bigl(\tfrac12\,\boldsymbol{\xi}_\theta\bigr)\otimes q_h \\
    \mathbf{x}_0 &= \mathbf{x}_h + \boldsymbol{\xi}_x
  \end{aligned}`,
  noise: [
    String.raw`\varepsilon\sim\mathcal{N}(0,\sigma_\varepsilon^2)`,
    String.raw`\boldsymbol{\xi}_v,\ \boldsymbol{\xi}_\omega,\ \boldsymbol{\xi}_\theta,\ \boldsymbol{\xi}_x \;\sim\; \mathcal{N}\bigl(\mathbf{0},\ \sigma_{\bullet}^2\,\mathbf{1}\bigr)`,
  ],
  rest: [
    String.raw`\lVert\mathbf{v}\rVert < v_s`,
    String.raw`\lVert\boldsymbol{\omega}\rVert < \omega_s`,
    String.raw`\max_f\,\bigl(-R(q)\,\mathbf{n}_f\cdot\hat{\mathbf{y}}\bigr) > \cos\alpha`,
  ],
  readout: String.raw`\text{@result@} = \operatorname*{arg\,max}_i\ \bigl(R(q)\,\mathbf{d}_i\bigr)\cdot\hat{\mathbf{y}}`,
  // ---- classic mode ----
  cRng: [
    String.raw`u \sim \mathcal{U}\{0,\,\dots,\,2^{32}-1\}`,
    String.raw`\text{@redraw@ } u \ge \bigl\lfloor 2^{32}/n \bigr\rfloor\, n`,
    String.raw`t = u \bmod n`,
  ],
  cHop: String.raw`\begin{aligned}
    \mathbf{v}_0 &= \Bigl(\frac{a_x - x}{T_a} + \xi_1,\;\; v_{\uparrow},\;\; \frac{a_z - z}{T_a} + \xi_2\Bigr) \\
    \boldsymbol{\omega}_0 &\sim \mathcal{N}\bigl(\mathbf{0},\ \sigma_s^2\,\mathbf{1}\bigr), \quad \lVert\boldsymbol{\omega}_0\rVert \ge \omega_{\min}
  \end{aligned}`,
  cHopNoise: [
    String.raw`v_{\uparrow} \sim \mathcal{U}(v_1,\ v_2)`,
    String.raw`\xi_{1},\ \xi_{2} \sim \mathcal{N}(0,\ \sigma_h^2)`,
  ],
  cTrack: [
    String.raw`(\mathbf{x}_j,\ q_j), \quad j = 0,\,\dots,\,J`,
    String.raw`u = \operatorname*{arg\,max}_i\ \bigl(R(q_J)\,\mathbf{d}_i\bigr)\cdot\hat{\mathbf{y}}`,
  ],
  cGroup: String.raw`G = \bigl\{\, g \in SO(3) \;:\; g\,\mathcal{P} = \mathcal{P} \,\bigr\}`,
  cPick: [
    String.raw`g \in G`,
    String.raw`g\,\mathbf{d}_t = \mathbf{d}_u`,
  ],
  cProof: String.raw`\begin{aligned}
    R(q_j \otimes g)\,\mathcal{P} + \mathbf{x}_j &= R(q_j)\,\mathcal{P} + \mathbf{x}_j \\
    R(q_J \otimes g)\,\mathbf{d}_t &= R(q_J)\,\mathbf{d}_u \;\approx\; \hat{\mathbf{y}}
  \end{aligned}`,
  cBlend: [
    String.raw`q_{\mathrm{shown}}(s) = q(s) \otimes \operatorname{slerp}\bigl(1,\ g;\ w(s/T_b)\bigr)`,
    String.raw`w(\zeta) = \begin{cases} 3\zeta^2 - 2\zeta^3, & \zeta < 1 \\[2pt] 1, & \zeta \ge 1 \end{cases}`,
  ],
  fFreq: [
    String.raw`f_i = \frac{n_i}{n}`,
    String.raw`\delta_i = k f_i - 1`,
  ],
  fBias: String.raw`b = \sqrt{\max\Bigl(0,\ \frac{1}{k}\sum_{i=1}^{k} \delta_i^2 \;-\; \frac{k-1}{n}\Bigr)}`,
  fPairs: [
    String.raw`f_{ij} = \frac{n_{ij}}{n-1}`,
    String.raw`\delta_{ij} = \frac{f_{ij}}{f_{i\cdot}\, f_{\cdot j}} - 1`,
  ],
  fDep: String.raw`c = \sqrt{\max\Bigl(0,\ \sum_{i,j} f_{i\cdot} f_{\cdot j}\, \delta_{ij}^2 \;-\; \frac{(k-1)^2}{n-1}\Bigr)}`,
  fRes: [
    String.raw`\varepsilon_b = \frac{\sqrt[4]{8\,(k-1)}}{\sqrt{n}}`,
    String.raw`\varepsilon_c = \frac{\sqrt[4]{8\,(k-1)^2}}{\sqrt{n}}`,
  ],
  cPlay: [
    String.raw`s = \tau_c\, t_{\mathrm{screen}}`,
    String.raw`j = \lfloor s/h \rfloor`,
    String.raw`q(s) = \operatorname{slerp}\bigl(q_j,\ q_{j+1};\ s/h - j\bigr)`,
  ],
};

// words inside formulas
const WORDS = {
  en: { otherwise: 'otherwise', sliding: 'while sliding', impulses: 'contact impulses', sweeps: 'sweeps', result: 'result', redraw: 'redraw while' },
  ru: { otherwise: 'иначе', sliding: 'при скольжении', impulses: 'контактные импульсы', sweeps: 'проходов', result: 'результат', redraw: 'повторять, пока' },
};

// Measured by: node dice/tools/fairness.mjs --n 80000 --seed 7 (see that file for the method).
// Re-run it and update this table after changing anything in physics.js or throw.js.
// b: bias, c: serial dependence of the natural-gesture run, robot: smallest and largest bias over the
// four robot gestures; all in percent. rerun: bias of the d6 with seeds 11 and 12.
export const FAIRNESS = {
  rolls: 80000,
  robotRolls: 40000,
  seed: 7,
  rerun: { die: 'd6', b: [0.41, 0] },
  rows: [
    { die: 'd4', k: 4, b: 0.76, c: 0.53, robot: [1.3, 4.2] },
    { die: 'd6', k: 6, b: 0.95, c: 1.28, robot: [1.2, 3.7] },
    { die: 'd8', k: 8, b: 0, c: 0, robot: [1.8, 2.3] },
    { die: 'd10', k: 10, b: 0.66, c: 0, robot: [0, 4.8] },
    { die: 'd%', k: 10, b: 0, c: 0, robot: [0.8, 4.8] },
    { die: 'd12', k: 12, b: 0.42, c: 1.42, robot: [3.2, 5.3] },
    { die: 'd20', k: 20, b: 0, c: 0, robot: [0, 4.3] },
  ],
};

// Threshold a perfectly fair die stays under about 95% of the time, in percent (see fRes).
const resolution = (dof, n) => (100 * Math.pow(8 * dof, 0.25)) / Math.sqrt(n);

const num = (x, digits = 2) => String(+x.toFixed(digits));

function params(lang) {
  const P = PHYS;
  const T = THROW;
  const rows =
    lang === 'ru'
      ? [
          ['g', `${P.g} см/с²`, 'ускорение свободного падения'],
          ['h', `1/${Math.round(1 / P.h)} с`, 'шаг интегрирования'],
          ['N', `${P.iterations}`, 'проходов Гаусса–Зейделя за шаг'],
          ['e', `${P.floor.e} / ${P.wall.e}`, 'коэффициент восстановления: дно / стенки'],
          ['\\mu', `${P.floor.mu} / ${P.wall.mu}`, 'трение Кулона: дно / стенки'],
          ['v_{\\mathrm{rest}}', `${P.restSpeed} см/с`, 'удары медленнее этого не отскакивают'],
          ['c_v,\\ c_\\omega', `${P.linDrag}, ${P.angDrag} 1/с`, 'сопротивление воздуха'],
          ['c_s', `${P.spinDrag} 1/с`, 'трение верчения в точке контакта'],
          ['\\rho', '1,2 г/см³', 'плотность кости (литьевая смола)'],
          ['\\tau', `${T.timeScale}`, 'замедление показа: секунд симуляции на секунду экрана'],
          ['v_{\\downarrow}', `${T.drop} см/с`, 'скорость вниз при отпускании'],
          ['\\kappa', `${T.roll}`, 'доля вращения «качения без проскальзывания»'],
          ['\\sigma_\\varepsilon,\\ \\sigma_v', `${T.noise.speedRel * 100}%, ${T.noise.speed} см/с`, 'шум скорости'],
          ['\\sigma_\\omega', `${T.noise.spin} рад/с`, 'шум угловой скорости'],
          ['\\sigma_\\theta', `${T.noise.angle} рад`, 'шум ориентации'],
          ['\\sigma_x', `${T.noise.pos} см`, 'шум положения'],
          ['v_s,\\ \\omega_s,\\ \\alpha', `${P.sleepSpeed} см/с, ${P.sleepSpin} рад/с, ${num((Math.acos(P.flatCos) * 180) / Math.PI)}°`, 'критерий покоя'],
        ]
      : [
          ['g', `${P.g} cm/s²`, 'gravity'],
          ['h', `1/${Math.round(1 / P.h)} s`, 'integration step'],
          ['N', `${P.iterations}`, 'Gauss–Seidel sweeps per step'],
          ['e', `${P.floor.e} / ${P.wall.e}`, 'restitution: floor / walls'],
          ['\\mu', `${P.floor.mu} / ${P.wall.mu}`, 'Coulomb friction: floor / walls'],
          ['v_{\\mathrm{rest}}', `${P.restSpeed} cm/s`, 'slower impacts do not bounce'],
          ['c_v,\\ c_\\omega', `${P.linDrag}, ${P.angDrag} 1/s`, 'air drag'],
          ['c_s', `${P.spinDrag} 1/s`, 'drilling friction at a contact'],
          ['\\rho', '1.2 g/cm³', 'density of the die (casting resin)'],
          ['\\tau', `${T.timeScale}`, 'slow motion: simulated seconds per displayed second'],
          ['v_{\\downarrow}', `${T.drop} cm/s`, 'downward speed at release'],
          ['\\kappa', `${T.roll}`, 'share of rolling-without-slipping spin'],
          ['\\sigma_\\varepsilon,\\ \\sigma_v', `${T.noise.speedRel * 100}%, ${T.noise.speed} cm/s`, 'velocity noise'],
          ['\\sigma_\\omega', `${T.noise.spin} rad/s`, 'angular velocity noise'],
          ['\\sigma_\\theta', `${T.noise.angle} rad`, 'orientation noise'],
          ['\\sigma_x', `${T.noise.pos} cm`, 'position noise'],
          ['v_s,\\ \\omega_s,\\ \\alpha', `${P.sleepSpeed} cm/s, ${P.sleepSpin} rad/s, ${num((Math.acos(P.flatCos) * 180) / Math.PI)}°`, 'rest criterion'],
        ];
  return rows;
}

function classicParams(lang) {
  const H = THROW.hop;
  const C = CLASSIC;
  return lang === 'ru'
    ? [
        ['n', '4 … 20', 'число граней кости'],
        ['v_1,\\ v_2', `${H.up[0]}, ${H.up[1]} см/с`, 'скорость подскока вверх'],
        ['T_a', `${H.aim} с`, 'время, за которое подскок донёс бы кость до точки прицеливания'],
        ['\\sigma_h', `${H.spread} см/с`, 'разброс горизонтальной скорости'],
        ['\\sigma_s,\\ \\omega_{\\min}', `${H.spin}, ${H.minSpin} рад/с`, 'вращение'],
        ['T_{\\max}', `${C.maxTime} с`, 'предельная длительность просчитанного броска'],
        ['T_b', `${C.blend} с`, 'время, за которое вводится поворот симметрии'],
        ['\\tau_c', `${C.timeScale}`, 'замедление показа: секунд симуляции на секунду экрана'],
        ['h', `1/${Math.round(1 / PHYS.h)} с`, 'шаг симуляции и записи'],
      ]
    : [
        ['n', '4 … 20', 'number of faces of the die'],
        ['v_1,\\ v_2', `${H.up[0]}, ${H.up[1]} cm/s`, 'upward speed of the hop'],
        ['T_a', `${H.aim} s`, 'time in which the hop would carry the die to its aim point'],
        ['\\sigma_h', `${H.spread} cm/s`, 'spread of the horizontal velocity'],
        ['\\sigma_s,\\ \\omega_{\\min}', `${H.spin}, ${H.minSpin} rad/s`, 'spin'],
        ['T_{\\max}', `${C.maxTime} s`, 'longest pre-computed roll allowed'],
        ['T_b', `${C.blend} s`, 'time over which the symmetry rotation is eased in'],
        ['\\tau_c', `${C.timeScale}`, 'slow motion: simulated seconds per displayed second'],
        ['h', `1/${Math.round(1 / PHYS.h)} s`, 'simulation and recording step'],
      ];
}

/** Size of each die's rotation group, counted from the geometry itself. */
function groupHtml(lang) {
  const ru = lang === 'ru';
  const head = ru ? ['кость', 'тело', 'вращений в $G$', 'подходящих $g$ для пары граней'] : ['die', 'solid', 'rotations in $G$', 'suitable $g$ for a pair of faces'];
  const solid = ru
    ? { d4: 'тетраэдр', d6: 'куб', d8: 'октаэдр', d10: 'пятиугольный трапецоэдр', d12: 'додекаэдр', d20: 'икосаэдр' }
    : { d4: 'tetrahedron', d6: 'cube', d8: 'octahedron', d10: 'pentagonal trapezohedron', d12: 'dodecahedron', d20: 'icosahedron' };
  const rows = DIE_IDS.filter((id) => id !== 'd100').map((id) => {
    const die = getDie(id);
    const name = id === 'd10' ? 'd10, d%' : id;
    return `<tr><td>${name}</td><td>${solid[id]}</td><td>${die.group.length}</td><td>${die.group.length / die.featureDirs.length}</td></tr>`;
  });
  return { head, rows: rows.join('') };
}

// ---- text -------------------------------------------------------------------
// Blocks: ['h', text] heading, ['p', html] paragraph, ['eq', key] display equation.
// $…$ inside paragraphs is inline TeX.
const TEXT = {};

TEXT.physics = {
  en: () => [
    ['p', 'In this mode nothing decides the result in advance. Your gesture, plus a little random noise, sets the initial state of a rigid body. From then on the die only obeys the equations below, and the answer is whatever it comes to rest on.'],
    ['h', '1. State of the die'],
    ['p', 'The die is a rigid body: position of the centre of mass $\\mathbf{x}$, orientation as a unit quaternion $q$, velocity $\\mathbf{v}$ and angular velocity $\\boldsymbol{\\omega}$ (world frame).'],
    ['eq', 'kinematics'],
    ['h', '2. Equations of motion'],
    ['p', 'Newton–Euler equations with gravity, a little air drag and the contact forces $\\mathbf{f}_j$ applied at arms $\\mathbf{r}_j$ from the centre of mass:'],
    ['eq', 'newton'],
    ['eq', 'euler'],
    ['eq', 'inertia'],
    ['p', 'The inertia tensor $\\mathbf{I}_0$ of the homogeneous polyhedron is integrated exactly by splitting it into tetrahedra. For the d4, d6, d8, d12 and d20 it is a multiple of the identity, so the gyroscopic term $\\boldsymbol{\\omega}\\times\\mathbf{I}\\boldsymbol{\\omega}$ vanishes. The d10 is slightly oblate and keeps it.'],
    ['h', '3. Shape and contacts'],
    ['p', 'A die with rounded edges is a convex core with vertices $\\mathbf{c}_j$ inflated by a ball of radius $r$. The tray is five planes $\\mathbf{n}\\cdot\\mathbf{p} = d$: the floor and four walls of unlimited height. Against a plane only the corner balls can touch, so the gap of corner $j$ and the arm to its contact point are'],
    ['eq', 'gap'],
    ['p', 'With the velocity of the contact point split into normal and tangential parts,'],
    ['eq', 'contactVel'],
    ['p', 'each contact obeys three laws. No penetration and no sticking (Signorini): the normal impulse $\\lambda_n$ can only push, and only when the gap is closed.'],
    ['eq', 'signorini'],
    ['p', "Newton's impact law with restitution $e$:"],
    ['eq', 'restitution'],
    ['p', 'Coulomb friction with coefficient $\\mu$: the tangential impulse stays inside the friction cone and opposes sliding.'],
    ['eq', 'coulomb'],
    ['p', 'An impulse $\\mathbf{J}$ at a contact changes both velocities, and the normal impulse needed to reach the wanted $u_n^{+}$ follows from that:'],
    ['eq', 'impulse'],
    ['eq', 'normalImpulse'],
    ['p', 'A point contact cannot resist spinning in place, so a small drilling friction damps the spin about the contact normal while the die touches a surface:'],
    ['eq', 'drilling'],
    ['h', '4. Numerical scheme'],
    ['p', 'Semi-implicit Euler with a fixed step $h$. The contact impulses of all touching corners are found together by projected Gauss–Seidel: the normal and friction updates above are swept $N$ times, clamping after each one. Any leftover penetration is removed by shifting the die out along the plane normal.'],
    ['eq', 'scheme'],
    ['h', '5. From the swipe to the initial conditions'],
    ['p', 'While you hold the die it follows your finger at a fixed height and tumbles. Its pose $\\mathbf{x}_h, q_h$ and tumble $\\boldsymbol{\\omega}_h$ at release are a deterministic function of the finger path, and $\\mathbf{v}_f$ is the finger velocity over the last 90 ms, measured in the plane of the tray. Gaussian noise is then added to every quantity:'],
    ['eq', 'initial'],
    ['eq', 'noise'],
    ['p', 'Here $R$ is the radius of the die and $\\tau$ the slow-motion factor: real dice settle in about half a second, so the simulation is shown slowed down, and a finger speed seen on the screen corresponds to a $1/\\tau$ times faster throw.'],
    ['h', '6. Reading the result'],
    ['p', 'The die is at rest when it has been slow for a moment with one face flat on the floor:'],
    ['eq', 'rest'],
    ['p', 'The result is the face whose outward normal $\\mathbf{d}_i$ points up. For the d4 the $\\mathbf{d}_i$ are the vertex directions: the value is read at the top corner. A die that stops without lying flat, cocked against a wall, gets a small random kick and rolls on.'],
    ['eq', 'readout'],
    ['h', '7. Parameters'],
    ['params'],
    ['h', '8. How fair is it?'],
    ['fairness'],
  ],
  ru: () => [
    ['p', 'В этом режиме результат никто не выбирает заранее. Ваш жест и небольшой случайный шум задают начальное состояние твёрдого тела. Дальше кость подчиняется только уравнениям ниже, а ответом становится та грань, на которой она остановилась.'],
    ['h', '1. Состояние кости'],
    ['p', 'Кость — твёрдое тело: положение центра масс $\\mathbf{x}$, ориентация в виде единичного кватерниона $q$, скорость $\\mathbf{v}$ и угловая скорость $\\boldsymbol{\\omega}$ (в мировой системе).'],
    ['eq', 'kinematics'],
    ['h', '2. Уравнения движения'],
    ['p', 'Уравнения Ньютона–Эйлера с силой тяжести, слабым сопротивлением воздуха и контактными силами $\\mathbf{f}_j$, приложенными на плечах $\\mathbf{r}_j$ от центра масс:'],
    ['eq', 'newton'],
    ['eq', 'euler'],
    ['eq', 'inertia'],
    ['p', 'Тензор инерции $\\mathbf{I}_0$ однородного многогранника считается точно, разбиением на тетраэдры. Для d4, d6, d8, d12 и d20 он кратен единичному, поэтому гироскопический член $\\boldsymbol{\\omega}\\times\\mathbf{I}\\boldsymbol{\\omega}$ исчезает. Кость d10 слегка сплюснута, и для неё он остаётся.'],
    ['h', '3. Форма и контакты'],
    ['p', 'Кость со скруглёнными рёбрами — это выпуклое ядро с вершинами $\\mathbf{c}_j$, «раздутое» шаром радиуса $r$. Трей — пять плоскостей $\\mathbf{n}\\cdot\\mathbf{p} = d$: дно и четыре бесконечно высокие стенки. Плоскости может коснуться только шар в вершине, поэтому зазор вершины $j$ и плечо до точки контакта равны'],
    ['eq', 'gap'],
    ['p', 'Скорость точки контакта раскладывается на нормальную и касательную части,'],
    ['eq', 'contactVel'],
    ['p', 'и каждый контакт подчиняется трём законам. Непроникновение и отсутствие прилипания (условие Синьорини): нормальный импульс $\\lambda_n$ может только отталкивать, и только при нулевом зазоре.'],
    ['eq', 'signorini'],
    ['p', 'Закон удара Ньютона с коэффициентом восстановления $e$:'],
    ['eq', 'restitution'],
    ['p', 'Трение Кулона с коэффициентом $\\mu$: касательный импульс лежит внутри конуса трения и направлен против скольжения.'],
    ['eq', 'coulomb'],
    ['p', 'Импульс $\\mathbf{J}$ в точке контакта меняет обе скорости, отсюда получается нормальный импульс, нужный для требуемой $u_n^{+}$:'],
    ['eq', 'impulse'],
    ['eq', 'normalImpulse'],
    ['p', 'Точечный контакт не сопротивляется вращению на месте, поэтому пока кость касается поверхности, небольшое трение верчения гасит вращение вокруг нормали:'],
    ['eq', 'drilling'],
    ['h', '4. Численная схема'],
    ['p', 'Полунеявный метод Эйлера с постоянным шагом $h$. Импульсы всех касающихся вершин ищутся совместно проекционным методом Гаусса–Зейделя: обновления нормального импульса и трения повторяются $N$ раз с отсечением после каждого. Остаточное проникновение убирается сдвигом кости вдоль нормали плоскости.'],
    ['eq', 'scheme'],
    ['h', '5. От свайпа к начальным условиям'],
    ['p', 'Пока вы держите кость, она следует за пальцем на постоянной высоте и кувыркается. Её поза $\\mathbf{x}_h, q_h$ и вращение $\\boldsymbol{\\omega}_h$ в момент отпускания однозначно определяются траекторией пальца, а $\\mathbf{v}_f$ — скорость пальца за последние 90 мс в плоскости трея. Затем к каждой величине добавляется гауссов шум:'],
    ['eq', 'initial'],
    ['eq', 'noise'],
    ['p', 'Здесь $R$ — радиус кости, а $\\tau$ — коэффициент замедления: настоящие кости успокаиваются примерно за полсекунды, поэтому симуляция показывается замедленно, и скорости пальца на экране соответствует бросок в $1/\\tau$ раз быстрее.'],
    ['h', '6. Чтение результата'],
    ['p', 'Кость считается остановившейся, когда она некоторое время движется медленно и одна из граней лежит на дне:'],
    ['eq', 'rest'],
    ['p', 'Результат — грань, внешняя нормаль $\\mathbf{d}_i$ которой смотрит вверх. Для d4 в роли $\\mathbf{d}_i$ выступают направления на вершины: значение читается у верхней вершины. Кость, которая замерла, не лёжа на грани (например, привалившись к стенке), получает небольшой случайный толчок и катится дальше.'],
    ['eq', 'readout'],
    ['h', '7. Параметры'],
    ['params'],
    ['h', '8. Насколько это честно?'],
    ['fairness'],
  ],
};

TEXT.classic = {
  en: () => [
    ['p', 'In this mode the result is decided before anything moves. A random number generator picks the value, and the animation is then built to end on it. The motion you see is still a real simulated roll: only the numerals on the die are arranged to fit.'],
    ['h', '1. The result'],
    ['p', 'The value comes from the cryptographic generator of the browser, <code>crypto.getRandomValues</code>. A 32-bit word $u$ is drawn and turned into one of $n$ faces by rejection sampling, which removes the small bias a plain remainder would have:'],
    ['eq', 'cRng'],
    ['p', 'Here $t$ is the face (for the d4, the vertex) that has to end up on top.'],
    ['h', '2. A hop, simulated ahead of time'],
    ['p', 'The die at $\\mathbf{x}$ hops up from where it lies with a random velocity and spin, aimed loosely at a random point $\\mathbf{a}$ near the middle of the tray:'],
    ['eq', 'cHop'],
    ['eq', 'cHopNoise'],
    ['p', 'The whole hop is run through the same rigid-body simulation as the Physics mode (its help sheet lists the equations). This takes a few milliseconds and happens before the first frame is drawn. Every step is recorded, and the face $u$ that ends up on top is noted:'],
    ['eq', 'cTrack'],
    ['p', 'If the die does not come to rest within $T_{\\max}$, or stops cocked against a wall, the hop is discarded and a new one is drawn. That happens in a few rolls out of a hundred at most.'],
    ['h', '3. Landing on the chosen value'],
    ['p', 'The simulated die shows $u$, the generator asked for $t$. Every die here is a symmetric solid $\\mathcal{P}$: there is a group of rotations that map it onto itself.'],
    ['eq', 'cGroup'],
    ['p', 'This group can carry any face onto any other, so there is always a rotation $g$ that puts face $t$ where face $u$ is:'],
    ['eq', 'cPick'],
    ['p', 'The die is then drawn with orientation $q_j \\otimes g$ instead of $q_j$ at every step. Because $g$ maps the solid onto itself, the die fills exactly the same space as before, so every bounce off the felt and the walls still looks right. Only the numerals have moved, and at the end face $t$ points up:'],
    ['eq', 'cProof'],
    ['groups'],
    ['p', 'When several rotations qualify, the one with the smallest angle is used.'],
    ['h', '4. Hiding the switch'],
    ['p', 'When the roll starts, the die still lies as the previous roll left it, so $g$ cannot be applied at once: the numerals would jump. It is eased in over the first $T_b$ of the flight, while the die is in the air and touches nothing:'],
    ['eq', 'cBlend'],
    ['p', 'For that moment the drawn die is turned slightly away from the simulated one, which cannot be noticed in free flight. Before the first bounce the two coincide again.'],
    ['h', '5. Playback'],
    ['p', 'The recorded steps are played back at $\\tau_c$ simulated seconds per second on screen, interpolating between neighbouring steps, linearly for the position and spherically for the orientation:'],
    ['eq', 'cPlay'],
    ['h', '6. Parameters'],
    ['cparams'],
    ['h', '7. Is it fair?'],
    ['p', 'Exactly as fair as the generator. The value is fixed in step 1, and nothing after it can change it: the simulation only decides how the die travels, and the symmetry rotation only decides which numeral is painted where.'],
  ],
  ru: () => [
    ['p', 'В этом режиме результат известен до того, как что-либо сдвинется. Значение выбирает генератор случайных чисел, а анимация затем строится так, чтобы закончиться на нём. Движение при этом остаётся настоящим просчитанным броском: под него подгоняется только расположение цифр на кости.'],
    ['h', '1. Результат'],
    ['p', 'Значение даёт криптографический генератор браузера, <code>crypto.getRandomValues</code>. Берётся 32-битное слово $u$ и превращается в одну из $n$ граней выборкой с отклонением, которая убирает небольшое смещение простого остатка от деления:'],
    ['eq', 'cRng'],
    ['p', 'Здесь $t$ — грань (для d4 — вершина), которая должна оказаться наверху.'],
    ['h', '2. Подскок, просчитанный заранее'],
    ['p', 'Кость в точке $\\mathbf{x}$ подскакивает с места со случайной скоростью и вращением, примерно в сторону случайной точки $\\mathbf{a}$ около середины трея:'],
    ['eq', 'cHop'],
    ['eq', 'cHopNoise'],
    ['p', 'Весь подскок прогоняется через ту же симуляцию твёрдого тела, что и в режиме «Физика» (уравнения есть в его справке). Это занимает несколько миллисекунд и происходит до первого кадра. Каждый шаг записывается, и запоминается грань $u$, оказавшаяся наверху:'],
    ['eq', 'cTrack'],
    ['p', 'Если кость не остановилась за $T_{\\max}$ или замерла, привалившись к стенке, подскок отбрасывается и разыгрывается новый. Так бывает не чаще нескольких раз на сотню бросков.'],
    ['h', '3. Как попасть в выбранное значение'],
    ['p', 'Просчитанная кость показывает $u$, а генератор выбрал $t$. Каждая кость здесь — симметричное тело $\\mathcal{P}$: существует группа вращений, переводящих его в себя.'],
    ['eq', 'cGroup'],
    ['p', 'Эта группа переводит любую грань в любую другую, поэтому всегда найдётся вращение $g$, ставящее грань $t$ на место грани $u$:'],
    ['eq', 'cPick'],
    ['p', 'После этого кость на каждом шаге рисуется с ориентацией $q_j \\otimes g$ вместо $q_j$. Поскольку $g$ переводит тело в себя, кость занимает в точности то же место, что и раньше, и все удары о дно и стенки по-прежнему выглядят правильно. Сдвинулись только цифры, и в конце вверх смотрит грань $t$:'],
    ['eq', 'cProof'],
    ['groups'],
    ['p', 'Если подходит несколько вращений, берётся то, у которого угол наименьший.'],
    ['h', '4. Как спрятать подмену'],
    ['p', 'В начале броска кость ещё лежит так, как её оставил предыдущий бросок, поэтому применить $g$ сразу нельзя: цифры перескочили бы. Поворот плавно вводится за первые $T_b$ полёта, пока кость в воздухе и ничего не касается:'],
    ['eq', 'cBlend'],
    ['p', 'В этот момент нарисованная кость слегка повёрнута относительно просчитанной, но в свободном полёте этого не заметить. К первому удару они снова совпадают.'],
    ['h', '5. Воспроизведение'],
    ['p', 'Записанные шаги проигрываются со скоростью $\\tau_c$ секунд симуляции на секунду экрана, с интерполяцией между соседними шагами: линейной для положения и сферической для ориентации:'],
    ['eq', 'cPlay'],
    ['h', '6. Параметры'],
    ['cparams'],
    ['h', '7. Честно ли это?'],
    ['p', 'Ровно настолько, насколько честен генератор. Значение фиксируется на шаге 1, и ничто после него изменить его не может: симуляция определяет только путь кости, а поворот симметрии — только то, какая цифра где нарисована.'],
  ],
};

function fairnessHtml(lang, tex, eq) {
  const F = FAIRNESS;
  if (!F.rows.length) return '';
  const ru = lang === 'ru';
  const pct = (x, digits = 2) => x.toLocaleString(lang, { minimumFractionDigits: digits, maximumFractionDigits: digits }) + '%';
  const count = (x) => x.toLocaleString(lang);
  const head = ru
    ? ['кость', 'смещение $b$ ($\\varepsilon_b$)', 'зависимость $c$ ($\\varepsilon_c$)', 'смещение у «робота»']
    : ['die', 'bias $b$ ($\\varepsilon_b$)', 'dependence $c$ ($\\varepsilon_c$)', 'bias, “robot”'];
  const rows = F.rows
    .map((r) => {
      const eb = resolution(r.k - 1, F.rolls);
      const ec = resolution((r.k - 1) ** 2, F.rolls);
      const cell = (x, eps) => `<td><span>${pct(x)}</span> <span class="eps">(${pct(eps)})</span></td>`;
      return `<tr><td>${r.die}</td>${cell(r.b, eb)}${cell(r.c, ec)}<td><span>${pct(r.robot[0], 1)} –</span> <span>${pct(r.robot[1], 1)}</span></td></tr>`;
    })
    .join('');
  const table = `<div class="table-wrap"><table class="fairness"><thead><tr>${head.map((h) => `<th>${inline(h, tex)}</th>`).join('')}</tr></thead><tbody>${rows}</tbody></table></div>`;

  // which of the ordinary-throw numbers are above their threshold
  const over = [];
  for (const r of F.rows) {
    if (r.b > resolution(r.k - 1, F.rolls)) over.push(`$b$ ${ru ? 'у' : 'of the'} ${r.die}`);
    if (r.c > resolution((r.k - 1) ** 2, F.rolls)) over.push(`$c$ ${ru ? 'у' : 'of the'} ${r.die}`);
  }
  const total = 2 * F.rows.length;
  const epsB = F.rows.map((r) => resolution(r.k - 1, F.rolls));
  const epsC = F.rows.map((r) => resolution((r.k - 1) ** 2, F.rolls));
  const span = (xs) => `${pct(Math.min(...xs), 1)} – ${pct(Math.max(...xs), 1)}`;
  const robotMax = pct(Math.max(...F.rows.map((r) => r.robot[1])), 1);
  const rerun = F.rerun.b.map((x) => pct(x)).join(ru ? ' и ' : ' and ');
  const example = ru ? '16,67% ± 0,17%' : '16.67% ± 0.17%';

  const text = ru
    ? {
        intro: `Тот же код, что работает на этой странице, был запущен без графики: по ${count(F.rolls)} бросков на кость с разнообразными жестами (касания и свайпы разной силы), каждый бросок начинается из позы, в которой закончился предыдущий. Честность измеряется двумя числами. Смещение $b$ показывает, насколько вероятности граней отличаются от $1/k$. Зависимость $c$ показывает, насколько результат зависит от предыдущего броска. У идеального генератора оба равны нулю. В скобках стоит порог $\\varepsilon$: значения ниже него неотличимы от нуля. «Робот» — худший случай: один и тот же жест из одной и той же позы, так что различается только шум; для него приведены наименьшее и наибольшее смещение по четырём жестам (касание и три свайпа разной силы, по ${count(F.robotRolls)} бросков).`,
        freq: `<b>Как это считается.</b> Пусть за $n$ бросков грань $i$ выпала $n_i$ раз, а $k$ — число граней. Относительное отклонение частоты грани от идеальной:`,
        bias: `Смещение — среднеквадратичное значение $\\delta_i$, из которого вычтен шум выборки:`,
        biasNote: `Вычитаемое $(k-1)/n$ — это среднее значение суммы у идеально честной кости: за конечное число бросков частоты не совпадают с $1/k$ в точности, даже если вероятности равны. Например, $b = 1\\%$ у d6 значит, что вероятности граней лежат в среднем в пределах ${example}.`,
        pairs: `Зависимость считается так же, но для пар соседних бросков. Пусть $n_{ij}$ — сколько раз сразу после грани $i$ выпала грань $j$, а $f_{i\\cdot} = \\sum_j f_{ij}$ и $f_{\\cdot j} = \\sum_i f_{ij}$ — частоты первой и второй грани в паре:`,
        dep: `Если броски независимы, то $f_{ij} = f_{i\\cdot} f_{\\cdot j}$ и все $\\delta_{ij} = 0$. Зависимость — среднеквадратичное значение $\\delta_{ij}$, тоже за вычетом шума выборки:`,
        res: `Поправка на шум точна только в среднем, поэтому и у идеально честной кости $b$ и $c$ получаются не ровно нулевыми. Стандартная ошибка поправки равна $\\sqrt{2\\nu}/n$, где $\\nu = k-1$ для $b$ и $\\nu = (k-1)^2$ для $c$. Порог $\\varepsilon$ — корень из двух таких ошибок; честная кость остаётся под ним примерно в 95% измерений:`,
        verdict: `При $n$ = ${count(F.rolls)} это $\\varepsilon_b$ = ${span(epsB)} и $\\varepsilon_c$ = ${span(epsC)}. ${over.length ? `Из ${total} чисел для обычных бросков порог превышает ${over.length === 1 ? 'одно' : over.length}: ${over.join(', ')}, что при таком количестве чисел ожидаемо. Два повторных прогона ${F.rerun.die} с другими зёрнами дали $b$ = ${rerun}.` : `Все ${total} чисел для обычных бросков лежат ниже порога.`} Итог: измеримого перекоса и зависимости у обычных бросков нет, а если они есть, то порядка этих порогов или меньше. У «робота» смещение настоящее, до ${robotMax}: когда жест повторяется идеально, шума не хватает, чтобы полностью стереть память о нём.`,
        outro: `Без шума симуляция детерминирована: одинаковый жест всегда даёт одну и ту же грань. Случайность рождается из шума, который удары многократно усиливают. Скрипт проверки: <code>dice/tools/fairness.mjs</code>.`,
      }
    : {
        intro: `The very code that runs on this page was run without graphics: ${count(F.rolls)} rolls per die with varied gestures (taps and swipes of different strength), every roll starting from the pose the previous one ended in. Fairness is measured by two numbers. The bias $b$ tells how far the face probabilities are from $1/k$. The dependence $c$ tells how much a result depends on the previous roll. Both are zero for a perfect generator. The threshold $\\varepsilon$ is given in parentheses: values below it cannot be told from zero. The “robot” is the worst case: the exact same gesture from the exact same pose every time, so only the noise differs; for it the smallest and the largest bias over four gestures are given (a tap and three swipes of different strength, ${count(F.robotRolls)} rolls each).`,
        freq: `<b>How it is computed.</b> Let face $i$ come up $n_i$ times in $n$ rolls, and let $k$ be the number of faces. The relative deviation of a face frequency from the ideal one is`,
        bias: `The bias is the root mean square of the $\\delta_i$ with the sampling noise subtracted:`,
        biasNote: `The subtracted $(k-1)/n$ is the mean of the sum for a perfectly fair die: in a finite number of rolls the frequencies never match $1/k$ exactly, even when the probabilities are equal. For example, $b = 1\\%$ for the d6 means that the face probabilities lie within ${example} on average.`,
        pairs: `The dependence is computed the same way, but for pairs of consecutive rolls. Let $n_{ij}$ be the number of times face $j$ came right after face $i$, and let $f_{i\\cdot} = \\sum_j f_{ij}$ and $f_{\\cdot j} = \\sum_i f_{ij}$ be the frequencies of the first and of the second face of a pair:`,
        dep: `If the rolls are independent, $f_{ij} = f_{i\\cdot} f_{\\cdot j}$ and every $\\delta_{ij} = 0$. The dependence is the root mean square of the $\\delta_{ij}$, again with the sampling noise subtracted:`,
        res: `The noise correction is exact only on average, so even a perfectly fair die does not give exactly zero $b$ and $c$. The standard error of the correction is $\\sqrt{2\\nu}/n$, where $\\nu = k-1$ for $b$ and $\\nu = (k-1)^2$ for $c$. The threshold $\\varepsilon$ is the square root of two such errors; a fair die stays under it in about 95% of measurements:`,
        verdict: `With $n$ = ${count(F.rolls)} this gives $\\varepsilon_b$ = ${span(epsB)} and $\\varepsilon_c$ = ${span(epsC)}. ${over.length ? `Of the ${total} numbers for ordinary throws ${over.length === 1 ? 'one is' : over.length + ' are'} above the threshold: ${over.join(', ')}, which is expected among that many numbers. Two more runs of the ${F.rerun.die} with other seeds gave $b$ = ${rerun}.` : `All ${total} numbers for ordinary throws are below the threshold.`} The bottom line: ordinary throws show no measurable bias or dependence, and if there is any, it is of the order of these thresholds or smaller. The bias of the “robot” is real, up to ${robotMax}: when the gesture is repeated perfectly, the noise is not enough to erase the memory of it completely.`,
        outro: `Without the noise the simulation is deterministic: the same gesture always gives the same face. The randomness comes from the noise, amplified many times over by the impacts. The test script is <code>dice/tools/fairness.mjs</code>.`,
      };
  const para = (x) => `<p>${inline(x, tex)}</p>`;
  return [
    para(text.intro), table,
    para(text.freq), eq('fFreq'),
    para(text.bias), eq('fBias'), para(text.biasNote),
    para(text.pairs), eq('fPairs'),
    para(text.dep), eq('fDep'),
    para(text.res), eq('fRes'),
    para(text.verdict), para(text.outro),
  ].join('');
}

function inline(text, tex) {
  return text.replace(/\$([^$]+)\$/g, (_, src) => tex(src, false));
}

let katexPromise = null;
function loadKatex() {
  if (!katexPromise) {
    katexPromise = new Promise((resolve, reject) => {
      const base = new URL('../lib/katex/', import.meta.url);
      const css = document.createElement('link');
      css.rel = 'stylesheet';
      css.href = new URL('katex.min.css', base);
      document.head.append(css);
      const js = document.createElement('script');
      js.src = new URL('katex.min.js', base);
      js.onload = () => resolve(window.katex);
      js.onerror = reject;
      document.head.append(js);
    });
  }
  return katexPromise;
}

/** Build the help sheet for the given language. */
export async function renderHelp(container, mode, lang, narrow = false) {
  let katex = null;
  try {
    katex = await loadKatex();
  } catch {
    /* fall back to showing the TeX source */
  }
  const tex = (src, display) => {
    if (!katex) return `<code>${src.replace(/&/g, '&amp;').replace(/</g, '&lt;')}</code>`;
    const localized = src.replace(/@(\w+)@/g, (_, w) => WORDS[lang][w]);
    return katex.renderToString(localized, { displayMode: display, throwOnError: false, strict: false, output: 'htmlAndMathml' });
  };
  const paramTable = (rows) =>
    `<div class="table-wrap"><table class="params"><tbody>${rows.map(([sym, value, what]) => `<tr><td>${tex(sym, false)}</td><td>${value}</td><td>${what}</td></tr>`).join('')}</tbody></table></div>`;
  const equation = (key) => {
    const eq = EQ[key];
    let src = eq;
    if (Array.isArray(eq)) src = narrow ? String.raw`\begin{gathered}${eq.join(String.raw` \\[5pt] `)}\end{gathered}` : eq.join(String.raw`, \qquad `);
    return `<div class="eq">${tex(src, true)}</div>`;
  };
  const html = TEXT[mode][lang]().map(([kind, body]) => {
    if (kind === 'h') return `<h3>${body}</h3>`;
    if (kind === 'p') return `<p>${inline(body, tex)}</p>`;
    if (kind === 'eq') return equation(body);
    if (kind === 'params') return paramTable(params(lang));
    if (kind === 'cparams') return paramTable(classicParams(lang));
    if (kind === 'groups') {
      const g = groupHtml(lang);
      return `<div class="table-wrap"><table><thead><tr>${g.head.map((h) => `<th>${inline(h, tex)}</th>`).join('')}</tr></thead><tbody>${g.rows}</tbody></table></div>`;
    }
    if (kind === 'fairness') return fairnessHtml(lang, tex, equation);
    return '';
  });
  container.innerHTML = html.join('');
}
