// Ties the sensing + mapping + exploration pieces together and advances them in simulation time.
import { buildColliders } from '../sensing/Colliders.js';
import { scan } from '../sensing/Lidar.js';
import { createOccupancyGrid, buildTruthFree } from './OccupancyGrid.js';
import { createExplorer } from './Explorer.js';
import { createMapCloud } from './MapCloud.js';
import { createSafety } from '../safety/Safety.js';

import { ROBOT_SCALE } from '../Robot.js';

const SENSOR_HEIGHT = 0.72 * ROBOT_SCALE; // LiDAR height above the floor (world metres)
const SCAN_PERIOD = 0.2; // s of sim time (5 Hz sweeps)
const WALL_CATS = new Set(['wall', 'fence', 'office']);
const catCode = (cat, id) => (cat === 'floor' ? 0 : id === 'ceiling' ? 1 : WALL_CATS.has(cat) ? 2 : 3);

export function createMapper({ layout, controller, robot, onScan }) {
  const world = buildColliders(layout);
  const cloud = createMapCloud(layout.meta.mapClipY);
  const safety = createSafety();
  let grid, truth, explorer, hitStore, trajectory;
  let mode = 'explore';
  let lastScan = null;
  let simSpeed = 1, sinceScan = SCAN_PERIOD, scans = 0, simTime = 0;
  const home = layout.robot.spawn.slice(0, 2);

  function build() {
    grid = createOccupancyGrid(layout.meta.bounds, 0.2);
    truth = buildTruthFree(grid, world);
    explorer = createExplorer({ grid, controller, truth, home, inflations: layout.meta.inflations });
    cloud.clear();
    hitStore = { x: [], y: [], z: [], cat: [], rawCat: [], seen: new Set() };
    trajectory = [];
    sinceScan = SCAN_PERIOD; scans = 0;
  }
  build();
  controller.setRoute([]);

  function update(realDt) {
    const dt = Math.min(realDt, 0.1) * simSpeed;
    sinceScan += dt;
    simTime += dt;
    if (sinceScan >= SCAN_PERIOD) {
      const p = controller.pose;
      const raw = scan(world, { x: p.x, y: p.y, z: SENSOR_HEIGHT, yaw: p.yaw });
      safety.observe(simTime, raw.hits, p, safety.dynLookup(world)); // track movers, predict 3 s, set speed limit
      const { hits, rays } = safety.filterScan(raw.rays, raw.hits); // movers stay out of the static map
      grid.integrate({ x: p.x, y: p.y, z: SENSOR_HEIGHT }, rays);
      cloud.add(hits);
      for (const h of hits) {
        const key = ((Math.round(h[0] * 4) + 1024) * 4096 + (Math.round(h[1] * 4) + 1024)) * 1024 + Math.round(h[2] * 4) + 64;
        if (hitStore.seen.has(key)) continue;
        hitStore.seen.add(key);
        hitStore.x.push(h[0]); hitStore.y.push(h[1]); hitStore.z.push(h[2]); hitStore.cat.push(catCode(h[3], h[4])); hitStore.rawCat.push(h[3]);
      }
      trajectory.push({ x: p.x, y: p.y, z: SENSOR_HEIGHT });
      lastScan = { rays, pose: { x: p.x, y: p.y, z: SENSOR_HEIGHT, yaw: p.yaw }, time: simTime, hits: hits.length };
      onScan?.({ rays, pose: { x: p.x, y: p.y, z: SENSOR_HEIGHT, yaw: p.yaw }, time: simTime });
      sinceScan = 0; scans++;
    }
    controller.setScale?.(safety.state.scale);
    if (mode === 'explore' && !safety.state.holdExplorer) explorer.update(dt); // wait in place while a mover threatens
    controller.update(dt);
  }

  return {
    update, cloud, world, safety,
    get simTime() { return simTime; },
    get lastScan() { return lastScan; },
    get grid() { return grid; },
    get explorer() { return explorer; },
    get hitStore() { return hitStore; },
    get trajectory() { return trajectory; },
    stats: () => ({ points: cloud.count(), scans, coverage: explorer.status.coverage, state: mode === 'explore' ? explorer.status.state : mode, travelled: explorer.status.travelled, frontiers: explorer.status.frontiers }),
    setSimSpeed: (v) => { simSpeed = v; },
    setMode(m) {
      mode = m;
      if (m === 'patrol') controller.setRoute(layout.navPath, { loop: true });
      else controller.setRoute([]);
    },
    getMode: () => mode,
    /** Step the simulation forward by `seconds` of sim time without rendering (used by tests / fast-forward). */
    advance(seconds) { for (let t = 0; t < seconds; t += 0.05) update(0.05 / simSpeed); },
    /** Wipe the map and put the robot back at its spawn pose. */
    reset() {
      robot.setPose(layout.robot.spawn, layout.robot.yaw);
      Object.assign(controller.pose, { x: layout.robot.spawn[0], y: layout.robot.spawn[1], yaw: layout.robot.yaw });
      controller.teleport(layout.robot.spawn[0], layout.robot.spawn[1], layout.robot.yaw);
      build();
      safety.reset();
      controller.setRoute([]);
    },
    dispose: () => cloud.dispose(),
  };
}
