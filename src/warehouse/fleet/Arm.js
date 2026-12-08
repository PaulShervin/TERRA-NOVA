// Palletizing robot arm: planar 2-link IK on a rotating turret, scripted pick -> place cycle building a 3-layer pallet.
import * as THREE from 'three';
import { rosToThree } from '../../core/coords.js';
import { createBatch } from '../boxBatch.js';
import { addPallet } from '../models/storage.js';

const L1 = 1.25, L2 = 1.25, GRIP = 0.3, BASE_Z = 0.8, SHOULDER = 0.35;
const BOX = { x: 0.46, y: 0.5, z: 0.28 };
const CARTON_KEYS = ['carton1', 'carton2', 'carton3'];
const ease = (t) => t * t * (3 - 2 * t);
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

export function createArm(m, cell) {
  const [bx, by] = cell.base;
  const root = new THREE.Group();
  root.name = cell.id;
  const mat = (k) => m[k];
  const box = (w, h, d, material, x, y, z) => { const o = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), material); o.position.set(x, y, z); return o; };

  const turret = new THREE.Group();
  turret.position.copy(rosToThree([bx, by, BASE_Z]));
  turret.add(new THREE.Mesh(new THREE.CylinderGeometry(0.3, 0.34, 0.2, 20), mat('armGrey')).translateY(0.1));
  const shoulder = new THREE.Group();
  shoulder.position.y = SHOULDER;
  shoulder.add(new THREE.Mesh(new THREE.CylinderGeometry(0.2, 0.2, 0.34, 18), mat('armOrange')).rotateX(Math.PI / 2));
  shoulder.add(box(L1, 0.22, 0.22, mat('armOrange'), L1 / 2, 0, 0));
  const elbow = new THREE.Group();
  elbow.position.x = L1;
  elbow.add(new THREE.Mesh(new THREE.CylinderGeometry(0.16, 0.16, 0.3, 18), mat('armGrey')).rotateX(Math.PI / 2));
  elbow.add(box(L2, 0.18, 0.18, mat('armOrange'), L2 / 2, 0, 0));
  const wrist = new THREE.Group();
  wrist.position.x = L2;
  wrist.add(new THREE.Mesh(new THREE.CylinderGeometry(0.1, 0.1, 0.2, 14), mat('armGrey')).rotateX(Math.PI / 2));
  wrist.add(box(GRIP, 0.1, 0.5, mat('darkSteel'), GRIP / 2, 0, 0));
  const held = box(BOX.z, BOX.x, BOX.y, mat('carton2'), GRIP + BOX.z / 2, 0, 0);
  held.visible = false;
  wrist.add(held);
  elbow.add(wrist); shoulder.add(elbow); turret.add(shoulder);
  root.add(turret);

  // pallet + placed cartons
  const pb = createBatch();
  addPallet(pb, 0, 0, 0, 1.0, 1.2);
  const pallet = pb.build({ name: `${cell.id}_pallet`, id: cell.id, category: 'pallet', model: 'pallet' }, m);
  pallet.position.copy(rosToThree([cell.pallet[0], cell.pallet[1], 0]));
  root.add(pallet);
  const slots = [];
  for (let l = 0; l < 3; l++) for (const ix of [-1, 1]) for (const iy of [-1, 1]) {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(BOX.x, BOX.z, BOX.y), mat(CARTON_KEYS[(l + ix + iy + 4) % 3]));
    const p = [cell.pallet[0] + ix * 0.25, cell.pallet[1] + iy * 0.28, 0.14 + BOX.z / 2 + l * (BOX.z + 0.01)];
    mesh.position.copy(rosToThree(p));
    mesh.visible = false;
    root.add(mesh);
    slots.push({ mesh, p });
  }
  const src = new THREE.Mesh(new THREE.BoxGeometry(BOX.x, BOX.z, BOX.y), mat('carton1'));
  root.add(src);

  const convTop = 0.92;
  const pickZ = convTop + BOX.z; // gripper tip touches the carton top
  const pick = [cell.pick[0], cell.pick[1]];
  const home = [pick[0] + 0.2, pick[1], 1.9];

  function solve(target) {
    const dx = target[0] - bx, dy = target[1] - by;
    const r = Math.hypot(dx, dy);
    const h = target[2] + GRIP - (BASE_Z + SHOULDER);
    const d = clamp(Math.hypot(r, h), 0.4, L1 + L2 - 0.02);
    const A = Math.acos(clamp((L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2), -1, 1));
    const beta = Math.acos(clamp((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d), -1, 1));
    const a1 = Math.atan2(h, r) + beta;
    const a2 = -(Math.PI - A);
    const yaw = Math.atan2(dy, dx);
    turret.rotation.y = yaw;
    shoulder.rotation.z = a1;
    elbow.rotation.z = a2;
    wrist.rotation.z = -Math.PI / 2 - (a1 + a2);
    held.rotation.x = yaw; // keep the carried carton world-aligned
  }

  let placed = 0, step = 0, t = 0, cur = home.slice(), from = home.slice(), clearTimer = 0, slideT = 1;
  const script = (k) => {
    const s = slots[k].p;
    const top = Math.max(1.9, s[2] + BOX.z + 0.75);
    return [
      { to: [pick[0], pick[1], pickZ + 0.55], dur: 0.7 },
      { to: [pick[0], pick[1], pickZ], dur: 0.55 },
      { to: null, dur: 0.25, act: 'grip' },
      { to: [pick[0], pick[1], pickZ + 0.6], dur: 0.5 },
      { to: [s[0], s[1], top], dur: 1.1 },
      { to: [s[0], s[1], s[2] + BOX.z / 2], dur: 0.6 },
      { to: null, dur: 0.25, act: 'release' },
      { to: [s[0], s[1], top], dur: 0.5 },
      { to: home, dur: 0.9, act: 'feed' },
    ];
  };
  let seq = script(0);
  src.position.copy(rosToThree([pick[0], pick[1], convTop + BOX.z / 2]));
  solve(home);

  function update(dt) {
    if (clearTimer > 0) {
      clearTimer -= dt;
      if (clearTimer <= 0) { slots.forEach((s) => { s.mesh.visible = false; }); placed = 0; seq = script(0); step = 0; t = 0; }
      return;
    }
    if (slideT < 1) {
      slideT = Math.min(1, slideT + dt / 1.4);
      src.visible = true;
      src.position.copy(rosToThree([pick[0] - 1.4 * (1 - ease(slideT)), pick[1], convTop + BOX.z / 2]));
    }
    t += dt;
    const st = seq[step];
    if (st.to) {
      const k = ease(clamp(t / st.dur, 0, 1));
      cur = [from[0] + (st.to[0] - from[0]) * k, from[1] + (st.to[1] - from[1]) * k, from[2] + (st.to[2] - from[2]) * k];
      solve(cur);
    }
    if (t >= st.dur) {
      if (st.to) from = st.to.slice();
      if (st.act === 'grip') { held.visible = true; src.visible = false; }
      if (st.act === 'release') { held.visible = false; slots[placed].mesh.visible = true; placed += 1; }
      if (st.act === 'feed') { slideT = 0; src.visible = true; }
      step += 1; t = 0;
      if (step >= seq.length) {
        step = 0;
        if (placed >= slots.length) { clearTimer = 4; } else seq = script(placed);
      }
    }
  }

  const dispose = () => root.traverse((o) => { if (o.isMesh) o.geometry.dispose(); });
  root.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; o.userData.category = 'machinery'; } });
  return { root, update, dispose };
}
