// Accumulates boxes / cylinders (object-local ROS frame) per material and merges them into ONE mesh per material.
// Racks with hundreds of pallets and cartons therefore cost a handful of draw calls instead of thousands.
import * as THREE from 'three';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { group } from '../models/parts.js';

export function createBatch() {
  const buckets = new Map();
  const push = (key, geo) => {
    if (!buckets.has(key)) buckets.set(key, []);
    buckets.get(key).push(geo);
  };
  return {
    /** Axis-aligned box: ROS size [sx,sy,sz] centred at ROS-local [cx,cy,cz]; optional yaw about the up axis. */
    box(key, size, c, yaw = 0) {
      const g = new THREE.BoxGeometry(size[0], size[2], size[1]);
      if (yaw) g.rotateY(yaw);
      g.translate(c[0], c[2], -c[1]);
      push(key, g);
    },
    /** Vertical cylinder (axis = up). */
    cyl(key, r, h, c, seg = 12) {
      const g = new THREE.CylinderGeometry(r, r, h, seg).translate(c[0], c[2], -c[1]);
      push(key, g);
    },
    /** Cylinder lying along ROS y (axis horizontal, across the object) - used for conveyor rollers. */
    cylY(key, r, len, c, seg = 8) {
      const g = new THREE.CylinderGeometry(r, r, len, seg).rotateX(Math.PI / 2).translate(c[0], c[2], -c[1]);
      push(key, g);
    },
    /** Merge everything into one Mesh per material key and wrap in a layout-entry group. */
    build(entry, materials, extra = []) {
      const kids = [];
      for (const [key, geos] of buckets) {
        const mat = materials[key];
        if (!mat) throw new Error(`Unknown material "${key}" in ${entry.model}`);
        const merged = mergeGeometries(geos);
        geos.forEach((g) => g.dispose());
        kids.push(new THREE.Mesh(merged, mat));
      }
      return group(entry, [...kids, ...extra]);
    },
  };
}

/** Small deterministic RNG seeded from a string (stable look across reloads / validation runs). */
export function seeded(str) {
  let h = 2166136261;
  for (let i = 0; i < str.length; i++) { h ^= str.charCodeAt(i); h = Math.imul(h, 16777619); }
  return () => {
    h += 0x6d2b79f5;
    let t = h;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
