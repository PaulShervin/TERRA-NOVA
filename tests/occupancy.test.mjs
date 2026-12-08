import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createOccupancyGrid, UNKNOWN, FREE, OCC, OBSTACLE_Z_MAX } from '../src/mapping/OccupancyGrid.js';

const BOUNDS = { xMin: -10, xMax: 10, yMin: -10, yMax: 10 };
const ray = (dx, dy, dz, range, hit, cat = 'wall') => ({ dx, dy, dz, range, hit, cat, id: cat });
const at = (g, x, y) => g.stateAt(g.idx(...g.toCell(x, y)));

test('grid dimensions and coordinate round-trip', () => {
  const g = createOccupancyGrid(BOUNDS, 0.2);
  assert.equal(g.W, 100);
  assert.equal(g.H, 100);
  const [i, j] = g.toCell(1.05, -2.35);
  const [x, y] = g.toWorld(i, j);
  assert.ok(Math.abs(x - 1.05) <= 0.1 && Math.abs(y + 2.35) <= 0.1);
  assert.equal(at(g, 0, 0), UNKNOWN);
});

test('hit marks the end cell occupied and traversed cells free (after repeated scans)', () => {
  const g = createOccupancyGrid(BOUNDS, 0.2);
  const pose = { x: 0, y: 0, z: 0.5 };
  const rays = [ray(1, 0, 0, 5, true)];
  for (let k = 0; k < 3; k++) g.integrate(pose, rays);
  assert.equal(at(g, 5.0, 0), OCC);
  for (const x of [0.5, 1.5, 2.5, 3.5]) assert.equal(at(g, x, 0), FREE, `free at x=${x}`);
  assert.equal(at(g, 7, 0), UNKNOWN, 'beyond the hit is unknown');
  assert.equal(at(g, 2, 5), UNKNOWN, 'off-ray cell untouched');
});

test('miss (no hit) carves free space to max range without any occupied cell', () => {
  const g = createOccupancyGrid(BOUNDS, 0.2);
  for (let k = 0; k < 3; k++) g.integrate({ x: 0, y: 0, z: 0.5 }, [ray(0, 1, 0, 6, false, null)]);
  assert.equal(at(g, 0, 3), FREE);
  for (let j = 0; j < g.H; j++) for (let i = 0; i < g.W; i++) assert.notEqual(g.stateAt(g.idx(i, j)), OCC);
});

test('height band: hits above 1.5 m are not occupied; hits inside the band are', () => {
  const g = createOccupancyGrid(BOUNDS, 0.2);
  const pose = { x: 0, y: 0, z: 0.5 };
  // rising ray: hit height = 0.5 + 0.3*range = 2.9 m (> 1.5) at horizontal distance ~ 7.6
  const hi = ray(Math.sqrt(1 - 0.09), 0, 0.3, 8, true);
  assert.ok(pose.z + hi.dz * hi.range > OBSTACLE_Z_MAX);
  // gently rising ray: hit height = 0.5 + 0.05*8 = 0.9 m (inside band)
  const mid = ray(0, Math.sqrt(1 - 0.0025), 0.05, 8, true);
  for (let k = 0; k < 3; k++) g.integrate(pose, [hi, mid]);
  const [hx, hy] = [hi.dx * hi.range, 0];
  assert.notEqual(at(g, hx, hy), OCC, 'overhead hit ignored');
  assert.equal(at(g, 0, mid.dy * mid.range), OCC, 'in-band hit occupied');
  // no occupied cell anywhere along the overhead ray
  for (let d = 0; d < 9; d += 0.2) assert.notEqual(at(g, d, 0), OCC);
});

test('floor hits and hits below 0.1 m never mark obstacles', () => {
  const g = createOccupancyGrid(BOUNDS, 0.2);
  const pose = { x: 0, y: 0, z: 0.8 };
  const down = ray(Math.cos(0.3), 0, -Math.sin(0.3), 2.5, true, 'floor'); // lands on the floor
  const low = ray(0, 1, -0.1, 3, true, 'machinery'); // z = 0.8 - 0.3 = 0.5: in band -> OCC (control)
  const verylow = ray(0, -1, -0.26, 3, true, 'machinery'); // z = 0.02 < 0.1
  for (let k = 0; k < 3; k++) g.integrate(pose, [down, low, verylow]);
  assert.notEqual(at(g, down.dx * down.range, 0), OCC);
  assert.equal(at(g, 0, low.dy * low.range), OCC);
  assert.notEqual(at(g, 0, -verylow.dy * -verylow.range), OCC);
});

test('log-odds stay clamped and rays leaving the grid do not throw', () => {
  const g = createOccupancyGrid(BOUNDS, 0.2);
  for (let k = 0; k < 50; k++) g.integrate({ x: 9.5, y: 0, z: 0.5 }, [ray(1, 0, 0, 20, true), ray(0, 1, 0, 3, true)]);
  for (const v of g.logOdds) assert.ok(v >= -2 && v <= 5);
});
