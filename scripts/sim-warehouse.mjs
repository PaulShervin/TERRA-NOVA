// Headless closed-loop test: simulated LiDAR (static racks + moving fleet) -> occupancy grid -> frontier explorer.
// Usage: node scripts/sim-warehouse.mjs [maxSimSeconds] [seed] [noFleet]
import * as THREE from 'three';
import { buildWarehouseLayout } from '../src/warehouse/layout/index.js';
import { buildColliders } from '../src/sensing/Colliders.js';
import { scan } from '../src/sensing/Lidar.js';
import { createOccupancyGrid, buildTruthFree } from '../src/mapping/OccupancyGrid.js';
import { createExplorer } from '../src/mapping/Explorer.js';
import { createRobotController } from '../src/RobotController.js';
import { ROBOT_SCALE } from '../src/Robot.js';
import { createSafety } from '../src/safety/Safety.js';
import { createWarehouseFleet } from '../src/warehouse/fleet/Fleet.js';

const maxT = Number(process.argv[2] ?? 1500);
let seed = Number(process.argv[3] ?? 7);
const withFleet = process.argv[4] !== 'noFleet';
const rng = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
const L = buildWarehouseLayout();
const world = buildColliders(L);
const grid = createOccupancyGrid(L.meta.bounds, 0.2);
const truth = buildTruthFree(grid, world);
const mock = { setPose() {}, wheels: [], lidarHead: { rotation: {} } };
const ctl = createRobotController(mock, [], L.robot);
ctl.setRoute([]);
const ex = createExplorer({ grid, controller: ctl, truth, home: L.robot.spawn.slice(0, 2) });
const mats = new Proxy({}, { get: (t, k) => (t[k] ??= new THREE.MeshBasicMaterial()) });
const fleet = createWarehouseFleet({ layout: L, materials: mats, robotPose: ctl.pose });
if (withFleet) world.items.push(...fleet.colliders);

const safety = createSafety();
if (process.argv[5] === 'nosafety') safety.state.enabled = false;
if (process.argv[5] === 'nofilter') safety.state.filter = false;
const lv = { clear: 0, slow: 0, stop: 0 };
const dt = 0.05; let sinceScan = 1, t = 0, hitsDyn = 0, minGap = Infinity;
const t0 = Date.now();
for (; t < maxT; t += dt) {
  sinceScan += dt;
  if (sinceScan >= 0.2) {
    const raw = scan(world, { x: ctl.pose.x, y: ctl.pose.y, z: 0.72 * ROBOT_SCALE, yaw: ctl.pose.yaw }, rng);
    safety.observe(t, raw.hits, ctl.pose, safety.dynLookup(world));
    const { rays } = safety.filterScan(raw.rays, raw.hits);
    grid.integrate({ x: ctl.pose.x, y: ctl.pose.y, z: 0.72 * ROBOT_SCALE }, rays);
    sinceScan = 0;
  }
  if (withFleet) fleet.update(dt);
  lv[safety.state.level] += dt;
  if (safety.state.level === 'stop' && Math.round(t / dt) % 200 === 0) { const th = safety.state.threat; console.log(`  STOP t=${t.toFixed(0)} robot=(${ctl.pose.x.toFixed(1)},${ctl.pose.y.toFixed(1)}) yaw=${ctl.pose.yaw.toFixed(2)} by ${th?.track.id} ${th?.track.state} d=${th?.track.dist?.toFixed(2)} r=${th?.track.r} why=${th?.why}`); }
  ctl.setScale(safety.state.scale);
  if (!safety.state.holdExplorer) ex.update(dt);
  ctl.update(dt);
  if (withFleet) for (const a of fleet.agents) { // distance between robot centre and each moving agent's centre
    const g = Math.hypot(a.state.x - ctl.pose.x, a.state.y - ctl.pose.y) - a.radius;
    if (g < minGap) minGap = g;
    if (g < 0.2) { hitsDyn++; if (hitsDyn % 8 === 1) console.log(`  overlap t=${t.toFixed(0)} ${a.id} mode=${a.mode} g=${g.toFixed(2)} robot=(${ctl.pose.x.toFixed(1)},${ctl.pose.y.toFixed(1)}) agent=(${a.state.x.toFixed(1)},${a.state.y.toFixed(1)})`); }
  }
  if (ex.status.state === 'complete') break;
  if (Math.round(t / dt) % 2400 === 0) console.log(`t=${t.toFixed(0)}s state=${ex.status.state} cov=${(ex.status.coverage * 100).toFixed(1)}% frontiers=${ex.status.frontiers} dist=${ex.status.travelled.toFixed(0)}m pos=(${ctl.pose.x.toFixed(1)},${ctl.pose.y.toFixed(1)})`);
}
console.log(`END t=${t.toFixed(0)}s state=${ex.status.state} coverage=${(ex.status.coverage * 100).toFixed(1)}% travelled=${ex.status.travelled.toFixed(0)}m robot-vs-fleet min gap=${minGap.toFixed(2)}m overlap-samples=${hitsDyn} safety[clear/slow/stop s]=${lv.clear.toFixed(0)}/${lv.slow.toFixed(0)}/${lv.stop.toFixed(0)} wall-clock=${((Date.now() - t0) / 1000).toFixed(1)}s`);
