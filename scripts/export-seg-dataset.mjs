// Export synthetic 3D LiDAR voxel features + ground-truth 4-class labels across cave, industrial, and warehouse.
// Seed 1 -> train split; Seed 2 -> test split (no leakage). Output: data/seg_dataset.json
import fs from 'node:fs';
import path from 'node:path';
import * as THREE from 'three';
import { buildCaveWorld } from '../src/cave/CaveGeometry.js';
import { createCaveMapper } from '../src/cave/CaveMapper.js';
import { buildLayout } from '../src/layout/index.js';
import { buildWarehouseLayout } from '../src/warehouse/layout/index.js';
import { buildColliders } from '../src/sensing/Colliders.js';
import { scan } from '../src/sensing/Lidar.js';
import { createOccupancyGrid, buildTruthFree } from '../src/mapping/OccupancyGrid.js';
import { createExplorer } from '../src/mapping/Explorer.js';
import { createRobotController } from '../src/RobotController.js';
import { createSafety } from '../src/safety/Safety.js';
import { createWarehouseFleet } from '../src/warehouse/fleet/Fleet.js';
import { extractVoxelFeatures, NUM_FEATURES } from '../src/slam/segFeatures.js';

const wallCats = new Set(['wall', 'fence', 'office']);
const catCode = (cat, id) => (cat === 'floor' ? 0 : id === 'ceiling' ? 1 : wallCats.has(cat) ? 2 : 3);
const mats = new Proxy({}, { get: (t, k) => (t[k] ??= new THREE.MeshBasicMaterial()) });

function makeRng(seed) {
  let rs = seed * 7919;
  return () => ((rs = (rs * 16807) % 2147483647) / 2147483647);
}

function collectCave(seed, maxT = 110) {
  Math.random = makeRng(seed);
  const world = buildCaveWorld();
  const spawn = world.config.robot;
  const ctl = createRobotController({ setPose() {}, wheels: [], lidarHead: { rotation: {} } }, [], { spawn: [spawn.spawn[0], spawn.spawn[1], 0], yaw: spawn.yaw });
  const mapper = createCaveMapper({ world, controller: ctl, explorerOptions: { sizeWeight: 0.12 }, slamOptions: { seed } });
  for (let t = 0; t < maxT; t += 0.05) { mapper.update(0.05); if (mapper.stats().state === 'complete') break; }
  const h = mapper.hitStore, n = h.x.length, pts = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) { pts[3 * i] = h.x[i]; pts[3 * i + 1] = h.y[i]; pts[3 * i + 2] = h.z[i]; }
  const vps = new Float32Array(mapper.trajectory.length * 3);
  mapper.trajectory.forEach((q, i) => { vps[3 * i] = q.x; vps[3 * i + 1] = q.y; vps[3 * i + 2] = (world.floor.floorAt(q.x, q.y) ?? 0) + 1; });
  return { pts, vps, cats: Uint8Array.from(h.cat) };
}

function collectBoxWorld(kind, seed, maxT = 160) {
  const rng = makeRng(seed);
  Math.random = rng;
  const L = kind === 'warehouse' ? buildWarehouseLayout() : buildLayout();
  const world = buildColliders(L);
  const grid = createOccupancyGrid(L.meta.bounds, 0.2);
  const truth = buildTruthFree(grid, world);
  const ctl = createRobotController({ setPose() {}, wheels: [], lidarHead: { rotation: {} } }, [], L.robot);
  ctl.setRoute([]);
  const ex = createExplorer({ grid, controller: ctl, truth, home: L.robot.spawn.slice(0, 2), sizeWeight: 0.12 });
  const fleet = kind === 'warehouse' ? createWarehouseFleet({ layout: L, materials: mats, robotPose: ctl.pose }) : null;
  if (fleet) { world.items.push(...fleet.colliders); for (let w = 0; w < (seed - 1) * 30; w += 1) fleet.update(1); }
  const safety = createSafety();
  const hits = { x: [], y: [], z: [], cat: [], seen: new Set() }, vps = [];
  const SENSOR_Z = 0.72 * 1.35;
  let since = 0.2;
  for (let t = 0; t < maxT; t += 0.05) {
    since += 0.05;
    if (since >= 0.2) {
      const p = ctl.pose, pose = { x: p.x, y: p.y, z: SENSOR_Z, yaw: p.yaw };
      const raw = scan(world, pose, rng);
      safety.observe(t, raw.hits, p, safety.dynLookup(world));
      const f = safety.filterScan(raw.rays, raw.hits);
      grid.integrate(pose, f.rays);
      for (const h of f.hits) {
        const key = ((Math.round(h[0] * 4) + 1024) * 4096 + (Math.round(h[1] * 4) + 1024)) * 1024 + Math.round(h[2] * 4) + 64;
        if (hits.seen.has(key)) continue;
        hits.seen.add(key); hits.x.push(h[0]); hits.y.push(h[1]); hits.z.push(h[2]); hits.cat.push(catCode(h[3], h[4]));
      }
      vps.push(p.x, p.y, SENSOR_Z);
      since = 0;
    }
    ctl.setScale?.(safety.state.scale);
    if (!safety.state.holdExplorer) ex.update(0.05);
    if (fleet) fleet.update(0.05);
    ctl.update(0.05);
    if (ex.status.state === 'complete') break;
  }
  const n = hits.x.length, pts = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) { pts[3 * i] = hits.x[i]; pts[3 * i + 1] = hits.y[i]; pts[3 * i + 2] = hits.z[i]; }
  return { pts, vps: Float32Array.from(vps), cats: Uint8Array.from(hits.cat) };
}

function toVoxelSamples({ pts, vps, cats }) {
  const { list, vidx, features, valid } = extractVoxelFeatures(pts, { viewpoints: vps });
  const counts = Array.from({ length: list.length }, () => [0, 0, 0, 0]);
  for (let p = 0; p < cats.length; p++) counts[vidx[p]][cats[p]]++;
  const X = [], y = [];
  for (let i = 0; i < list.length; i++) {
    if (!valid[i]) continue;
    const c = counts[i];
    let best = 0;
    for (let k = 1; k < 4; k++) if (c[k] > c[best]) best = k;
    const row = [];
    for (let f = 0; f < NUM_FEATURES; f++) row.push(+features[i * NUM_FEATURES + f].toFixed(5));
    X.push(row);
    y.push(best);
  }
  return { X, y };
}

const out = { features: NUM_FEATURES, classes: ['floor', 'ceiling', 'wall', 'object'], train: { X: [], y: [], env: [] }, test: { X: [], y: [], env: [] } };
for (const env of ['cave', 'industrial', 'warehouse']) {
  for (const [seed, split] of [[1, 'train'], [2, 'test']]) {
    const raw = env === 'cave' ? collectCave(seed) : collectBoxWorld(env, seed);
    const { X, y } = toVoxelSamples(raw);
    for (let i = 0; i < X.length; i++) {
      out[split].X.push(X[i]);
      out[split].y.push(y[i]);
      out[split].env.push(env);
    }
    console.log(`${env} seed=${seed} (${split}): ${X.length} voxels`);
  }
}

fs.mkdirSync('data', { recursive: true });
fs.writeFileSync('data/seg_dataset.json', JSON.stringify(out));
console.log(`Saved data/seg_dataset.json (train=${out.train.X.length}, test=${out.test.X.length})`);
