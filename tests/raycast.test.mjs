import { test } from 'node:test';
import assert from 'node:assert/strict';
import { buildColliders, castRay } from '../src/sensing/Colliders.js';
import { scan } from '../src/sensing/Lidar.js';

const near = (a, b, eps = 1e-6) => assert.ok(Math.abs(a - b) <= eps, `${a} != ${b}`);
const layout = {
  meta: { bounds: { xMin: -20, xMax: 20, yMin: -20, yMax: 20 }, ceilingY: 8 },
  objects: [
    { id: 'box_1', category: 'machinery', model: 'box', position: [5, 0, 0], size: [2, 2, 2], yaw: 0 },
    { id: 'box_rot', category: 'storage', model: 'box', position: [-6, 0, 0], size: [2, 2, 2], yaw: Math.PI / 4 },
    { id: 'drum_1', category: 'obstacle', model: 'drum', position: [0, 8, 0], size: [1, 1, 2] },
    { id: 'deco', category: 'machinery', model: 'box', position: [0, -5, 0], size: [2, 2, 2], yaw: 0, params: { decor: true } },
    { id: 'floor_1', category: 'floor', model: 'floor', position: [0, 0, 0], size: [40, 40, 0.1], yaw: 0 },
  ],
};
const world = buildColliders(layout);

test('decor, pathways and floor are not colliders; cylinders are', () => {
  const ids = new Set(world.items.map((i) => i.id));
  assert.ok(ids.has('box_1') && ids.has('drum_1'));
  assert.ok(!ids.has('deco') && !ids.has('floor_1'));
  assert.equal(world.items.find((i) => i.id === 'drum_1').t, 'c');
  assert.equal(world.ceilingZ, 8);
});

test('axis-aligned box: front face at 4 m', () => {
  const h = castRay(world, 0, 0, 1, 1, 0, 0, 25);
  assert.equal(h.id, 'box_1');
  assert.equal(h.cat, 'machinery');
  near(h.t, 4);
});

test('box rotated 45 deg: corner hit at 6 - sqrt(2)', () => {
  const h = castRay(world, 0, 0, 1, -1, 0, 0, 25);
  assert.equal(h.id, 'box_rot');
  near(h.t, 6 - Math.SQRT2, 1e-6);
});

test('vertical cylinder: side wall at 7.5 m, top cap from above at 3 m', () => {
  const side = castRay(world, 0, 0, 1, 0, 1, 0, 25);
  assert.equal(side.id, 'drum_1');
  near(side.t, 7.5);
  const top = castRay(world, 0, 8, 5, 0, 0, -1, 25);
  assert.equal(top.id, 'drum_1');
  near(top.t, 3);
});

test('floor hit at oz / |dz| inside the footprint; downward ray outside the footprint misses', () => {
  const f = castRay(world, 10, 10, 2, 0, 0, -1, 25);
  assert.equal(f.cat, 'floor');
  near(f.t, 2);
  assert.equal(castRay(world, 30, 30, 2, 0, 0, -1, 25), null);
});

test('ceiling hit, maxT limit, and miss', () => {
  const c = castRay(world, 10, -10, 1, 0, 0, 1, 25);
  assert.equal(c.id, 'ceiling');
  near(c.t, 7);
  assert.equal(castRay(world, 0, 0, 1, 1, 0, 0, 3), null, 'box is beyond maxT');
  assert.equal(castRay(world, 0, 0, 1, 0, -1, 0, 25), null, 'decor box is invisible, nothing else there');
});

test('ray passing above a box does not hit it', () => {
  assert.equal(castRay(world, 0, 0, 2.5, 1, 0, 0, 25), null);
});

test('Lidar.scan: deterministic hit distance with zero noise', () => {
  const cfg = { beams: 2, elevMinDeg: 0, elevMaxDeg: 0, azStepDeg: 90, maxRange: 25, minRange: 0.3, noiseSigma: 0 };
  const { rays, hits } = scan(world, { x: 0, y: 0, z: 1, yaw: 0 }, () => 0.5, cfg);
  assert.equal(rays.length, 8);
  near(rays[0].range, 4);
  assert.ok(rays[0].hit && rays[0].id === 'box_1');
  near(rays[1].range, 7.5); // +y azimuth 90 deg: drum
  assert.equal(rays[1].id, 'drum_1');
  assert.ok(hits.length >= 3);
  const h = hits.find((p) => p[4] === 'box_1');
  near(h[0], 4);
  near(h[2], 1);
});

test('Lidar.scan ignores returns closer than minRange', () => {
  const cfg = { beams: 2, elevMinDeg: 0, elevMaxDeg: 0, azStepDeg: 180, maxRange: 25, minRange: 0.3, noiseSigma: 0 };
  const { rays } = scan(world, { x: 4.8, y: 0, z: 1, yaw: Math.PI }, () => 0.5, cfg); // box face is 0.2 m ahead of azimuth 0
  const r = rays.find((q) => q.dx > 0.9);
  assert.equal(r.hit, false);
});
