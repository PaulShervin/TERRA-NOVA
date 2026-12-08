// Mesh builders shared by static layout objects and the animated fleet: forklift, AMR, truck.
// Everything is built in the object-local ROS frame (x forward, z up) via the parts helpers.
import * as THREE from 'three';
import { box, cylinder, group } from '../../models/parts.js';
import { createBatch, seeded } from '../boxBatch.js';
import { addPallet, addLoad } from './storage.js';

const FORK_SCALE = 0.9;
/** Forklift bounding box (after FORK_SCALE) in the vehicle frame: x from -1.35 to 2.0. */
export const FORKLIFT = { size: [3.0, 1.1, 2.2], centreOffsetX: 0.29, scale: FORK_SCALE };

const wheelY = (mat, r, w, c) => {
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(r, r, w, 18), mat);
  mesh.rotation.x = Math.PI / 2;
  mesh.position.set(c[0], c[2], -c[1]);
  return mesh;
};

/** A pallet carrying a wrapped load, centred on a local origin (used on forks and on dynamic slots). */
export function loadedPallet(m, seed, w = 1.0, d = 1.1, h = 1.1) {
  const b = createBatch();
  const rng = seeded(seed);
  addPallet(b, 0, 0, 0, w, d);
  const hh = addLoad(b, rng, 0, 0, 0, w, d, h);
  b.box('wrap', [w + 0.02, d + 0.02, hh + 0.04], [0, 0, 0.14 + hh / 2]);
  return b.build({ name: 'pallet_load', id: seed, category: 'pallet', model: 'pallet' }, m);
}

/** Forklift. Returns the root group plus handles for animation (lift carriage, carried load, wheels). */
export function buildForklift(m, seed = 'fl') {
  const root = new THREE.Group();
  root.name = 'forklift';
  const body = new THREE.Group();
  body.scale.setScalar(FORK_SCALE);
  body.position.x = -FORKLIFT.centreOffsetX;
  root.add(body);
  const add = (...o) => o.forEach((x) => body.add(x));

  add(box(m.forkOrange, [2.0, 1.0, 0.5], [-0.3, 0, 0.5]));
  add(box(m.forkOrange, [0.6, 1.0, 0.8], [-1.05, 0, 0.9])); // counterweight
  add(box(m.darkSteel, [0.7, 0.9, 0.12], [0.15, 0, 0.82])); // floor plate / dash base
  add(box(m.navy, [0.5, 0.55, 0.14], [-0.4, 0, 0.93])); // seat
  add(box(m.navy, [0.12, 0.5, 0.46], [-0.66, 0, 1.2]));
  add(box(m.darkSteel, [0.06, 0.06, 0.5], [0.28, 0, 1.1], [0, 0.5, 0])); // steering column
  add(cylinder(m.darkSteel, 0.16, 0.04, [0.38, 0, 1.3], 14));
  for (const x of [0.4, -0.85]) for (const y of [-0.45, 0.45]) add(box(m.darkSteel, [0.06, 0.06, 1.25], [x, y, 1.48]));
  add(box(m.darkSteel, [1.4, 1.05, 0.06], [-0.22, 0, 2.12])); // overhead guard
  add(box(m.ledAmber, [0.12, 0.12, 0.12], [-0.9, 0, 2.2]));
  add(wheelY(m.tyre, 0.33, 0.24, [0.5, 0.5, 0.33]), wheelY(m.tyre, 0.33, 0.24, [0.5, -0.5, 0.33]));
  const rear = [wheelY(m.tyre, 0.26, 0.2, [-1.05, 0.45, 0.26]), wheelY(m.tyre, 0.26, 0.2, [-1.05, -0.45, 0.26])];
  add(...rear);
  // fixed mast + moving carriage
  for (const y of [-0.34, 0.34]) add(box(m.darkSteel, [0.1, 0.1, 2.3], [0.88, y, 1.15]));
  add(box(m.darkSteel, [0.1, 0.8, 0.1], [0.88, 0, 2.28]));
  const mast2 = new THREE.Group();
  for (const y of [-0.26, 0.26]) mast2.add(box(m.steel, [0.08, 0.08, 2.0], [0.97, y, 1.1]));
  add(mast2);
  const lift = new THREE.Group();
  lift.position.set(1.0, 0.12, 0); // three axes: position.y is the carriage height
  lift.add(box(m.steel, [0.06, 0.9, 0.85], [0.02, 0, 0.45]));
  for (const y of [-0.3, 0.3]) lift.add(box(m.steel, [1.15, 0.12, 0.06], [0.62, y, 0.03]));
  const carry = loadedPallet(m, `${seed}_carry`);
  carry.position.set(0.62, 0.06, 0);
  carry.visible = false;
  lift.add(carry);
  add(lift);

  root.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
  return { root, lift, mast2, carry, wheels: [...rear], centreX: FORKLIFT.centreOffsetX };
}

/** Warehouse AMR: low drive unit with lift plate, safety mast + flag, status LEDs and an optional tote stack. */
export const AMR = { size: [1.0, 0.68, 1.2] };

export function buildAmr(m, { totes = true, tint = 'amrBlue' } = {}) {
  const root = new THREE.Group();
  root.name = 'amr';
  const add = (...o) => o.forEach((x) => root.add(x));
  add(box(m.darkSteel, [0.96, 0.62, 0.16], [0, 0, 0.14]));
  add(box(m[tint], [0.92, 0.6, 0.1], [0, 0, 0.27]));
  add(box(m.amrWhite, [0.3, 0.3, 0.03], [0, 0, 0.34]));
  add(cylinder(m.amrWhite, 0.24, 0.04, [0, 0, 0.36], 20));
  add(box(m.ledCyan, [0.02, 0.5, 0.035], [0.47, 0, 0.2]));
  add(box(m.ledAmber, [0.02, 0.4, 0.03], [-0.47, 0, 0.2]));
  add(cylinder(m.lidar ?? m.darkSteel, 0.06, 0.07, [0.4, 0, 0.4], 14));
  add(cylinder(m.darkSteel, 0.012, 0.95, [-0.4, 0.26, 0.78], 6));
  add(box(m.flag, [0.2, 0.01, 0.13], [-0.3, 0.26, 1.12]));
  const tote = new THREE.Group();
  tote.add(box(m.signBlue, [0.6, 0.4, 0.24], [0, 0, 0.5]));
  tote.add(box(m.rackBeam, [0.6, 0.4, 0.24], [0, 0, 0.75]));
  tote.add(box(m.cartonWhite, [0.5, 0.34, 0.2], [0, 0, 0.97]));
  tote.visible = false;
  add(tote);
  root.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
  return { root, tote, hasTotes: totes };
}

/** Static fork/AMR composites for the layout JSON (parked vehicles). */
export function forkliftComposite(e, m) {
  const f = buildForklift(m, e.id);
  f.carry.visible = !!e.params?.loaded;
  if (e.params?.loaded) f.lift.position.y = 0.35;
  return group(e, [f.root]);
}
export function amrComposite(e, m) {
  const a = buildAmr(m);
  a.tote.visible = !!e.params?.loaded;
  return group(e, [a.root]);
}

/** Tractor + 13.6 m trailer, forward = +x, rear doors at x = -8. Used by the animated dock trucks. */
export const TRUCK = { rearX: -8.0, length: 16.4, width: 2.6, wheelR: 0.5 };

export function buildTruck(m, { cab = 'truckBlue', trailer = 'truckWhite' } = {}) {
  const root = new THREE.Group();
  root.name = 'truck';
  const add = (...o) => o.forEach((x) => root.add(x));
  add(box(m[trailer], [13.6, 2.55, 3.0], [-1.2, 0, 2.55]));
  add(box(m.darkSteel, [13.6, 2.3, 0.45], [-1.2, 0, 0.75])); // chassis
  add(box(m[cab], [13.62, 2.57, 0.28], [-1.2, 0, 3.9])); // roof stripe
  for (const y of [-1.285, 1.285]) add(box(m[cab], [9.0, 0.02, 0.5], [-1.2, y, 1.8])); // livery band
  add(box(m.darkSteel, [0.05, 2.0, 2.7], [-8.02, 0, 2.55])); // closed rear doors
  add(box(m.bumper, [0.12, 2.4, 0.28], [-8.08, 0, 0.72])); // rear bumper
  add(box(m[cab], [2.5, 2.5, 2.6], [6.9, 0, 2.0]));
  add(box(m.glass, [0.05, 2.1, 1.0], [8.17, 0, 2.5]));
  add(box(m.darkSteel, [0.6, 2.4, 0.5], [8.0, 0, 0.7]));
  const wheels = [];
  for (const x of [-6.6, -5.3, -4.0, 5.9, 7.7]) {
    for (const y of [-1.1, 1.1]) {
      const w = wheelY(m.tyre, TRUCK.wheelR, 0.34, [x, y, TRUCK.wheelR]);
      wheels.push(w);
      add(w);
    }
  }
  root.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; o.userData.category = 'vehicle'; } });
  return { root, wheels };
}
