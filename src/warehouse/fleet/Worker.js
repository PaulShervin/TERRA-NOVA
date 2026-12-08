// Low-poly warehouse worker (hi-vis vest, hard hat) with a walk / work animation. Local axes: x forward, y up (three).
import * as THREE from 'three';

export function buildWorker(m, tint = 'hiVis') {
  const root = new THREE.Group();
  root.name = 'worker';
  const mesh = (geo, mat, x, y, z) => { const o = new THREE.Mesh(geo, mat); o.position.set(x, y, z); return o; };
  const legGeo = new THREE.BoxGeometry(0.13, 0.86, 0.15).translate(0, -0.43, 0);
  const armGeo = new THREE.BoxGeometry(0.1, 0.52, 0.1).translate(0, -0.26, 0);
  const legs = [-1, 1].map((s) => {
    const g = new THREE.Group();
    g.position.set(0, 0.9, s * 0.1);
    g.add(new THREE.Mesh(legGeo, m.navy));
    g.add(mesh(new THREE.BoxGeometry(0.22, 0.08, 0.15), m.darkSteel, 0.04, -0.86, 0));
    root.add(g);
    return g;
  });
  const arms = [-1, 1].map((s) => {
    const g = new THREE.Group();
    g.position.set(0, 1.42, s * 0.24);
    g.add(new THREE.Mesh(armGeo, m[tint]));
    g.add(mesh(new THREE.BoxGeometry(0.09, 0.09, 0.09), m.skin, 0, -0.55, 0));
    root.add(g);
    return g;
  });
  root.add(mesh(new THREE.BoxGeometry(0.24, 0.55, 0.4), m[tint], 0, 1.17, 0));
  root.add(mesh(new THREE.BoxGeometry(0.255, 0.07, 0.41), m.amrWhite, 0, 1.2, 0)); // reflective stripes
  root.add(mesh(new THREE.BoxGeometry(0.255, 0.07, 0.41), m.amrWhite, 0, 1.0, 0));
  root.add(mesh(new THREE.SphereGeometry(0.11, 14, 10), m.skin, 0.01, 1.63, 0));
  root.add(mesh(new THREE.SphereGeometry(0.128, 14, 8, 0, Math.PI * 2, 0, Math.PI / 2), m.helmet, 0.01, 1.66, 0));
  root.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; o.userData.category = 'person'; } });

  /** speed in m/s drives the stride; `working` adds an arm motion for stationary workers. */
  const animate = (time, speed, working) => {
    const stride = Math.min(1, speed / 0.9);
    const ph = time * 6.5;
    legs[0].rotation.z = Math.sin(ph) * 0.55 * stride;
    legs[1].rotation.z = -Math.sin(ph) * 0.55 * stride;
    arms[0].rotation.z = -Math.sin(ph) * 0.5 * stride + (working ? -0.9 + Math.sin(time * 2.2) * 0.25 : 0);
    arms[1].rotation.z = Math.sin(ph) * 0.5 * stride + (working ? -0.9 + Math.cos(time * 2.6) * 0.25 : 0);
    root.position.y = Math.abs(Math.sin(ph)) * 0.025 * stride;
  };
  return { root, animate };
}
