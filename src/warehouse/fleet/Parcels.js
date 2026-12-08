// Parcels riding the overhead sorter loop: one InstancedMesh, per-instance size + colour, positions advanced along a polyline.
import * as THREE from 'three';
import { rosToThree } from '../../core/coords.js';

const PALETTE = ['#b98d5c', '#c9a06a', '#9d7648', '#dcdcd6', '#2f6fb5', '#e0a92a', '#d2d6d9'];

export function createParcels(m, path, beltTopZ, count, speed = 0.9) {
  const geo = new THREE.BoxGeometry(1, 1, 1);
  const mesh = new THREE.InstancedMesh(geo, m.parcel, count);
  mesh.name = 'sorter_parcels';
  mesh.frustumCulled = false;
  mesh.userData.category = 'storage';
  mesh.castShadow = true;

  const segs = path.map((p, i) => {
    const q = path[(i + 1) % path.length];
    return { p, len: Math.hypot(q[0] - p[0], q[1] - p[1]), ang: Math.atan2(q[1] - p[1], q[0] - p[0]), q };
  });
  const total = segs.reduce((a, s) => a + s.len, 0);
  let seed = 7;
  const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
  const items = Array.from({ length: count }, (_, i) => ({
    s: (i / count) * total + (rnd() - 0.5) * 0.4,
    l: 0.35 + rnd() * 0.3, w: 0.28 + rnd() * 0.2, h: 0.2 + rnd() * 0.3,
  }));
  const col = new THREE.Color();
  items.forEach((it, i) => mesh.setColorAt(i, col.set(PALETTE[Math.floor(rnd() * PALETTE.length)])));
  mesh.instanceColor.needsUpdate = true;

  const mat4 = new THREE.Matrix4(), quat = new THREE.Quaternion(), scl = new THREE.Vector3(), axis = new THREE.Vector3(0, 1, 0);
  let dist = 0;
  function update(dt) {
    dist = (dist + speed * dt) % total;
    items.forEach((it, i) => {
      let s = (it.s + dist) % total;
      let k = 0;
      while (s > segs[k].len) { s -= segs[k].len; k += 1; }
      const sg = segs[k];
      const x = sg.p[0] + Math.cos(sg.ang) * s, y = sg.p[1] + Math.sin(sg.ang) * s;
      quat.setFromAxisAngle(axis, sg.ang);
      scl.set(it.l, it.h, it.w);
      mat4.compose(rosToThree([x, y, beltTopZ + it.h / 2]), quat, scl);
      mesh.setMatrixAt(i, mat4);
    });
    mesh.instanceMatrix.needsUpdate = true;
  }
  update(0);
  return { mesh, update, dispose: () => { geo.dispose(); mesh.dispose(); } };
}
