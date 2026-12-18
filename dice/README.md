# Dice Tray

A 3D dice roller for tabletop games: d4, d6, d8, d10, d% (tens), d12 and d20, one die at a time.
Lives at `/dice/` and does not depend on the rest of the site.

## Two modes

- **Classic.** A cryptographic random number generator picks the result first. Then a hop of the die is
  simulated ahead of time, and the die is turned by one of its own symmetry rotations so that the same motion
  ends with the picked value on top.
- **Physics.** Touch, swipe and let go. The gesture plus Gaussian noise gives the initial position,
  orientation, velocity and spin of a rigid body, which is then simulated in a tray with infinitely high walls.
  The result is the face the die comes to rest on.

The `?` button explains the current mode: how the classic animation is generated, or the equations behind
the simulation.

## Files

| Path | What |
|---|---|
| `index.html`, `style.css` | page and layout |
| `js/geometry.js` | polyhedra, numbering, mass properties, symmetry groups (pure math) |
| `js/physics.js` | rigid-body solver: semi-implicit Euler, projected Gauss–Seidel contacts (pure math) |
| `js/throw.js` | gesture and noise to initial conditions (pure math) |
| `js/render.js` | three.js scene: tray, lights, rounded dice, numerals, materials |
| `js/main.js` | UI, modes, frame loop |
| `js/help.js`, `js/i18n.js` | the help sheet with equations, English and Russian strings |
| `tools/fairness.mjs` | statistical test of the physics mode, runs in node |
| `lib/` | vendored three.js, KaTeX and the Cinzel font |

There is no build step. To run locally, serve the repository root with any static server, for example
`python3 -m http.server`, and open `/dice/`.

## Fairness test

    node dice/tools/fairness.mjs --n 80000 --seed 7

It runs the same `geometry.js`, `physics.js` and `throw.js` the page uses, without graphics, and prints, for
varied gestures, the bias of the face probabilities and the dependence between consecutive rolls (both with the
sampling noise removed, next to the threshold a fair die stays under), the bias left when an identical gesture
is repeated, and how sensitive the result is to the initial orientation. The in-app help quotes the bias and
dependence of the last run and gives their formulas.

## Third-party

- [three.js](https://threejs.org) r187, MIT, minified with esbuild: `lib/three/`
- [KaTeX](https://katex.org) 0.19.1, MIT, loaded only when the help is opened: `lib/katex/`
- [Cinzel](https://github.com/NDISCOVER/Cinzel) 700, SIL Open Font License 1.1: `lib/fonts/`
