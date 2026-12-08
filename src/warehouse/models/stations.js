// Fixed work-cell composites: chargers, stretch wrapper, pack stations, chutes, roller conveyors, robot-arm pedestal, offices.
import { box, cylinder, group } from '../../models/parts.js';
import { createBatch, seeded } from '../boxBatch.js';
import { addPallet, addLoad } from './storage.js';

export function charger(e, m) {
  const [sx, sy, sz] = e.size;
  const b = createBatch();
  b.box('darkSteel', [sx, sy * 0.55, sz], [0, 0, sz / 2]);
  b.box('amrWhite', [0.05, sy * 0.3, 0.5], [sx / 2 + 0.01, 0, 0.55]);
  b.box('ledGreen', [0.04, 0.2, 0.05], [sx / 2 + 0.01, 0, sz - 0.2]);
  b.box('rackGrey', [sx + 0.1, sy, 0.05], [0, 0, 0.03]);
  return b.build(e, m);
}

export function wrapper(e, m) {
  const [sx, sy, sz] = e.size;
  const rng = seeded(e.id);
  const b = createBatch();
  b.box('rackGrey', [sx, sy, 0.1], [0, 0, 0.05]);
  b.cyl('steel', Math.min(sx, sy) * 0.46, 0.14, [0, 0, 0.17], 28);
  addPallet(b, 0, 0, 0.24, 1.1, 1.2);
  const h = addLoad(b, rng, 0, 0, 0.24, 1.1, 1.2, 1.5);
  b.box('wrap', [1.14, 1.24, h + 0.04], [0, 0, 0.38 + h / 2]);
  b.box('forkOrange', [0.34, 0.34, sz - 0.1], [-sx / 2 + 0.25, sy / 2 - 0.3, (sz - 0.1) / 2 + 0.1]);
  b.box('amrWhite', [0.26, 0.5, 0.55], [-sx / 2 + 0.55, sy / 2 - 0.3, 1.2]);
  b.box('darkSteel', [0.5, 0.4, 0.8], [-sx / 2 + 0.25, -sy / 2 + 0.3, 0.5]);
  return b.build(e, m);
}

/** Pack station: bench with monitor, scale, carton stack, overhead light bar. size [2.2, 1.1, 1.8]. */
export function packstation(e, m) {
  const [sx, sy, sz] = e.size;
  const rng = seeded(e.id);
  const b = createBatch();
  b.box('desk', [sx, sy, 0.06], [0, 0, 0.93]);
  for (const ix of [-1, 1]) for (const iy of [-1, 1]) b.box('darkSteel', [0.06, 0.06, 0.9], [ix * (sx / 2 - 0.06), iy * (sy / 2 - 0.06), 0.45]);
  b.box('darkSteel', [sx - 0.1, sy - 0.2, 0.04], [0, 0, 0.3]);
  b.box('carton2', [0.5, 0.35, 0.2], [0.3, 0, 0.42]);
  b.box('darkSteel', [0.05, 0.05, 0.3], [sx * 0.2, -sy * 0.25, 1.1]);
  b.box('screen', [0.5, 0.04, 0.32], [sx * 0.2, -sy * 0.25, 1.35]);
  b.box('amrWhite', [0.36, 0.3, 0.06], [0.6, 0.1, 0.99]);
  for (let i = 0; i < 3; i++) b.box(['carton1', 'carton2', 'carton3'][Math.floor(rng() * 3)], [0.5, 0.4, 0.2 + rng() * 0.1], [-0.65, 0.05, 1.06 + i * 0.22]);
  for (const ix of [-1, 1]) b.box('darkSteel', [0.06, 0.06, sz - 0.9], [ix * (sx / 2 - 0.04), -sy / 2 + 0.05, 0.9 + (sz - 0.9) / 2]);
  b.box('ledCyan', [sx, 0.12, 0.05], [0, -sy / 2 + 0.05, sz - 0.03]);
  return b.build(e, m);
}

/** Inclined parcel chute from the overhead belt (+x = down-slope side). size [1.6, 1.0, belt height]. */
export function chute(e, m) {
  const [sx, sy, sz] = e.size;
  const rise = sz - 0.95;
  const ang = Math.atan2(rise, sx);
  const len = Math.hypot(sx, rise);
  const zc = 0.95 + rise / 2;
  return group(e, [
    box(m.steel, [len, sy, 0.05], [0, 0, zc], [0, ang, 0]),
    box(m.darkSteel, [len, 0.05, 0.3], [0, sy / 2, zc + 0.12], [0, ang, 0]),
    box(m.darkSteel, [len, 0.05, 0.3], [0, -sy / 2, zc + 0.12], [0, ang, 0]),
    box(m.darkSteel, [0.08, 0.08, sz - 0.1], [-sx / 2 + 0.1, sy / 2, (sz - 0.1) / 2]),
    box(m.darkSteel, [0.08, 0.08, sz - 0.1], [-sx / 2 + 0.1, -sy / 2, (sz - 0.1) / 2]),
    box(m.darkSteel, [0.08, 0.08, 0.95], [sx / 2 - 0.05, sy / 2, 0.475]),
    box(m.darkSteel, [0.08, 0.08, 0.95], [sx / 2 - 0.05, -sy / 2, 0.475]),
  ]);
}

/** Powered roller conveyor with side guards and a few cartons on it. size [L, 0.8, 1.4]. */
export function rollconv(e, m) {
  const [L, W, H] = e.size;
  const rng = seeded(e.id);
  const b = createBatch();
  for (const sy of [-1, 1]) {
    b.box('rackBeam', [L, 0.05, 0.2], [0, sy * (W / 2 - 0.03), 0.9]);
    const legs = Math.max(2, Math.round(L / 1.5) + 1);
    for (let i = 0; i < legs; i++) b.box('steel', [0.06, 0.06, 0.82], [-L / 2 + 0.1 + (i * (L - 0.2)) / (legs - 1), sy * (W / 2 - 0.03), 0.41]);
  }
  for (let x = -L / 2 + 0.08; x < L / 2; x += 0.14) b.cylY('rackGrey', 0.04, W - 0.12, [x, 0, 0.88]);
  const n = Math.floor(L / 1.1);
  for (let i = 0; i < n; i++) {
    const h = 0.25 + rng() * 0.2;
    b.box(['carton1', 'carton2', 'carton3'][Math.floor(rng() * 3)], [0.5, 0.4, h], [-L / 2 + 0.7 + i * 1.1, 0, 0.92 + h / 2]);
  }
  return b.build(e, m);
}

/** Robot-arm pedestal + control cabinet + signal tower (the moving arm itself belongs to the fleet). */
export function armcell(e, m) {
  const b = createBatch();
  b.cyl('darkSteel', 0.46, 0.8, [0, 0, 0.4], 24);
  b.cyl('rackGrey', 0.52, 0.08, [0, 0, 0.04], 24);
  b.box('amrWhite', [0.6, 0.5, 1.5], [0.95, 0.9, 0.75]);
  b.box('ledGreen', [0.5, 0.04, 0.06], [0.95, 0.64, 1.35]);
  b.cyl('darkSteel', 0.03, 1.1, [-0.7, -0.8, 0.55], 8);
  b.cyl('ledAmber', 0.06, 0.18, [-0.7, -0.8, 1.2], 10);
  return b.build(e, m);
}

/** Glass-walled office pod on the mezzanine. size [6, 5, 3.0]. */
export function office(e, m) {
  const [sx, sy, sz] = e.size;
  const rng = seeded(e.id);
  const b = createBatch();
  const run = (len, cx, cy, alongX, door) => {
    b.box('officeWall', alongX ? [len, 0.08, 0.95] : [0.08, len, 0.95], [cx, cy, 0.475]);
    b.box('glass', alongX ? [len, 0.04, sz - 1.25] : [0.04, len, sz - 1.25], [cx, cy, 0.95 + (sz - 1.25) / 2]);
    if (!door) b.box('officeWall', alongX ? [len, 0.1, 0.1] : [0.1, len, 0.1], [cx, cy, sz - 0.3]);
  };
  run(sx, 0, sy / 2, true); run(sx, 0, -sy / 2, true);
  run(sy, -sx / 2, 0, false); run(sy, sx / 2, 0, false);
  for (const ix of [-1, 0, 1]) for (const iy of [-1, 1]) b.box('darkSteel', [0.1, 0.1, sz - 0.2], [ix * (sx / 2), iy * (sy / 2), (sz - 0.2) / 2]);
  b.box('officeWall', [sx + 0.2, sy + 0.2, 0.14], [0, 0, sz - 0.07]);
  b.box('rackGrey', [1.1, 0.8, 0.45], [sx * 0.25, 0, sz + 0.22]); // roof AC unit
  for (let i = 0; i < 3; i++) {
    const x = -sx / 2 + 1.2 + i * 1.7;
    b.box('desk', [1.3, 0.7, 0.05], [x, -sy / 2 + 0.9, 0.74]);
    b.box('darkSteel', [0.05, 0.05, 0.72], [x - 0.6, -sy / 2 + 0.9, 0.36]); b.box('darkSteel', [0.05, 0.05, 0.72], [x + 0.6, -sy / 2 + 0.9, 0.36]);
    b.box('screen', [0.5, 0.04, 0.3], [x, -sy / 2 + 1.1, 1.0 + rng() * 0.02]);
    b.box('navy', [0.45, 0.45, 0.45], [x, -sy / 2 + 0.45, 0.4]);
  }
  b.box('signBlue', [1.6, 0.05, 1.0], [0, sy / 2 - 0.1, 1.6]); // wall board
  return b.build(e, m);
}
