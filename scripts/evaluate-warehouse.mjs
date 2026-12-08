// Evaluation harness for the WAREHOUSE (counterpart of scripts/evaluate.mjs for the cave): headless closed-loop runs of
// LiDAR -> occupancy grid -> frontier explorer with the live fleet, for several seeds and configurations:
//   full      : safety layer ON  + map filter ON   (the shipped system)
//   nosafety  : safety layer OFF + map filter ON
//   nofilter  : safety layer ON  + map filter OFF
//   nofleet   : no moving fleet at all (static baseline; safety + filter ON but nothing to react to)
// plus the frontier strategies nearest / balanced / large for `full` (balanced == the Explorer default, so it is the `full` row).
// Metrics: coverage, time, distance, TRUE contacts with movers (robot circle r=0.55 vs the agent's ORIENTED box), minimum
// clearance, seconds in SLOW / STOP, ghost-obstacle cells, label-free segmentation accuracy / mIoU, and (shadow) SLAM ATE / RPE.
// NOTE: the robot pose is GROUND TRUTH in these runs (the controller drives the true pose). SLAM runs in shadow mode exactly as in the
// cave harness: simulated noisy odometry + scan matching; it does not feed back into control. Odometry/ATE numbers therefore describe
// how well the estimator would localise on the trajectory the robot really drove, not closed-loop navigation on the estimate.
// Usage: node scripts/evaluate-warehouse.mjs [--seeds 1,2,3] [--time 600] [--configs full,nosafety,nofilter,nofleet]
//          [--strategies nearest,large] [--slam 1] [--out data/eval/warehouse_eval]
import fs from 'node:fs';
import path from 'node:path';
import * as THREE from 'three';
import { buildWarehouseLayout } from '../src/warehouse/layout/index.js';
import { buildColliders } from '../src/sensing/Colliders.js';
import { scan } from '../src/sensing/Lidar.js';
import { createOccupancyGrid, buildTruthFree, OCC, OBSTACLE_Z_MIN, OBSTACLE_Z_MAX } from '../src/mapping/OccupancyGrid.js';
import { createExplorer } from '../src/mapping/Explorer.js';
import { createRobotController } from '../src/RobotController.js';
import { ROBOT_SCALE } from '../src/Robot.js';
import { createSafety } from '../src/safety/Safety.js';
import { createWarehouseFleet } from '../src/warehouse/fleet/Fleet.js';
import { createSlamEstimator } from '../src/slam/SlamEstimator.js';
import { segmentPoints, evaluateSegmentation } from '../src/slam/Segmenter.js';

const arg = (name, def) => { const i = process.argv.indexOf('--' + name); return i > 0 ? process.argv[i + 1] : def; };
const seeds = arg('seeds', '1,2,3').split(',').map(Number), maxT = Number(arg('time', 600)), out = arg('out', 'data/eval/warehouse_eval');
const configNames = arg('configs', 'full,nosafety,nofilter,nofleet').split(',').filter(Boolean);
const extraStrategies = arg('strategies', 'nearest,large').split(',').filter(Boolean);
const useSlam = arg('slam', '1') !== '0';

const GHOST_TOL = 0.3; // m
const ROBOT_R = 0.55, DT = 0.05, SCAN_PERIOD = 0.2, SENSOR_Z = 0.72 * ROBOT_SCALE;
const FLEET_PHASE_S = 30; // seed k starts the fleet (k-1)*30 s into its (deterministic) schedule: seeds differ in fleet phase AND LiDAR noise
const STRATEGIES = { nearest: 0, balanced: 0.12, large: 0.5 }; // Explorer sizeWeight; balanced is the Explorer default
const CONFIGS = {
  full: { safety: true, filter: true, fleet: true },
  nosafety: { safety: false, filter: true, fleet: true },
  nofilter: { safety: true, filter: false, fleet: true },
  nofleet: { safety: true, filter: true, fleet: false },
};
// simulator category -> segmentation class (0 floor, 1 ceiling, 2 wall, 3 object); 'wall'/'fence'/'office' are enclosing structure, all else is an object
const wallCats = new Set(['wall', 'fence', 'office']);
const catCode = (cat, id) => (cat === 'floor' ? 0 : id === 'ceiling' ? 1 : wallCats.has(cat) ? 2 : 3);

const L = buildWarehouseLayout();
const mats = new Proxy({}, { get: (t, k) => (t[k] ??= new THREE.MeshBasicMaterial()) });

/** Gap (m) between the robot circle and an oriented box collider (negative = penetration). */
function boxGap(px, py, b) {
  const ex = px - b.cx, ey = py - b.cy, lx = b.c * ex + b.s * ey, ly = -b.s * ex + b.c * ey;
  return Math.hypot(Math.max(Math.abs(lx) - b.hx, 0), Math.max(Math.abs(ly) - b.hy, 0)) - ROBOT_R;
}

/** Distance (m) from a point to an item's 2D footprint (oriented box or circle). */
function footprintDist(x, y, it) {
  if (it.x0 - GHOST_TOL > x || it.x1 + GHOST_TOL < x || it.y0 - GHOST_TOL > y || it.y1 + GHOST_TOL < y) return Infinity;
  if (it.t === 'c') return Math.max(Math.hypot(x - it.cx, y - it.cy) - it.r, 0);
  const ex = x - it.cx, ey = y - it.cy, lx = it.c * ex + it.s * ey, ly = -it.s * ex + it.c * ey;
  return Math.hypot(Math.max(Math.abs(lx) - it.hx, 0), Math.max(Math.abs(ly) - it.hy, 0));
}

function runOne(cfgName, cfg, strategy, seed) {
  let rs = seed * 7919;
  const rng = () => ((rs = (rs * 16807) % 2147483647) / 2147483647);
  Math.random = rng; // in case any fleet code draws from Math.random
  const world = buildColliders(L);
  const grid = createOccupancyGrid(L.meta.bounds, 0.2);
  const truth = buildTruthFree(grid, world); // static ground truth (dynamic colliders are skipped), built before the fleet is added
  const ctl = createRobotController({ setPose() {}, wheels: [], lidarHead: { rotation: {} } }, [], L.robot);
  ctl.setRoute([]);
  const ex = createExplorer({ grid, controller: ctl, truth, home: L.robot.spawn.slice(0, 2), sizeWeight: STRATEGIES[strategy] });
  const fleet = createWarehouseFleet({ layout: L, materials: mats, robotPose: ctl.pose });
  const staticItems = world.items.slice();
  if (cfg.fleet) { world.items.push(...fleet.colliders); for (let w = 0; w < (seed - 1) * FLEET_PHASE_S; w += 1) fleet.update(1); }
  const safety = createSafety();
  safety.state.enabled = cfg.safety; safety.state.filter = cfg.filter;
  const slam = useSlam && strategy === 'balanced' ? createSlamEstimator({ seed }) : null;
  slam?.init({ x: ctl.pose.x, y: ctl.pose.y, yaw: ctl.pose.yaw });

  const hits = { x: [], y: [], z: [], cat: [], seen: new Set() }, vps = [];
  const lv = { clear: 0, slow: 0, stop: 0 };
  const inContact = new Map();
  let contactEpisodes = 0, contactS = 0, minGap = Infinity, sinceScan = SCAN_PERIOD, t = 0;
  const t0 = Date.now();
  for (; t < maxT; t += DT) {
    sinceScan += DT;
    if (sinceScan >= SCAN_PERIOD) {
      const p = ctl.pose, pose = { x: p.x, y: p.y, z: SENSOR_Z, yaw: p.yaw };
      const raw = scan(world, pose, rng);
      safety.observe(t, raw.hits, p, safety.dynLookup(world));
      const f = safety.filterScan(raw.rays, raw.hits);
      grid.integrate(pose, f.rays);
      if (slam) { // the cave estimator expects per-ray relZ (height above floor) and floorLike
        const rays = f.rays.map((r) => (r.hit ? { ...r, relZ: SENSOR_Z + r.dz * r.range, floorLike: r.cat === 'floor' } : r));
        slam.update(p, rays, t);
      }
      for (const h of f.hits) { // voxel-deduplicated hit store (0.25 m) with the simulator category, as in CaveMapper
        const key = ((Math.round(h[0] * 4) + 1024) * 4096 + (Math.round(h[1] * 4) + 1024)) * 1024 + Math.round(h[2] * 4) + 64;
        if (hits.seen.has(key)) continue;
        hits.seen.add(key); hits.x.push(h[0]); hits.y.push(h[1]); hits.z.push(h[2]); hits.cat.push(catCode(h[3], h[4]));
      }
      vps.push(p.x, p.y, SENSOR_Z);
      sinceScan = 0;
    }
    if (cfg.fleet) fleet.update(DT);
    lv[safety.state.level] += DT;
    ctl.setScale(safety.state.scale);
    if (!safety.state.holdExplorer) ex.update(DT);
    ctl.update(DT);
    if (cfg.fleet) {
      let any = false;
      for (const c of fleet.colliders) {
        const g = boxGap(ctl.pose.x, ctl.pose.y, c);
        if (g < minGap) minGap = g;
        const touching = g <= 0;
        if (touching) { any = true; if (!inContact.get(c.id)) contactEpisodes++; }
        inContact.set(c.id, touching);
      }
      if (any) contactS += DT;
    }
    if (ex.status.state === 'complete') break;
  }

  // ghost obstacles: OCC cells that the static ground truth says are free. strict = literal cell test; adj = more than GHOST_TOL (0.3 m) (continuous distance) from every
  // static obstacle footprint, which removes rasterisation artefacts (thin walls can have NO cell centre inside them) and the permanently
  // standing station workers (real obstacles that are not in `truth`).
  const standing = [...staticItems, ...fleet.colliders.filter((c) => String(c.id).startsWith('station_worker_'))].filter((it) => it.z1 >= OBSTACLE_Z_MIN && it.z0 <= OBSTACLE_Z_MAX);
  let ghost = 0, ghostAdj = 0;
  for (let j = 0; j < grid.H; j++) for (let i = 0; i < grid.W; i++) {
    const k = grid.idx(i, j);
    if (grid.stateAt(k) !== OCC || truth.truth[k] === 0) continue;
    ghost++;
    const [x, y] = grid.toWorld(i, j);
    if (!standing.some((it) => footprintDist(x, y, it) <= GHOST_TOL)) ghostAdj++;
  }

  const pts = new Float32Array(hits.x.length * 3);
  for (let i = 0; i < hits.x.length; i++) { pts[3 * i] = hits.x[i]; pts[3 * i + 1] = hits.y[i]; pts[3 * i + 2] = hits.z[i]; }
  const seg = evaluateSegmentation(segmentPoints(pts, { viewpoints: Float32Array.from(vps) }).labels, Uint8Array.from(hits.cat));
  const iou = Object.fromEntries(seg.perClass.map((c) => [c.name, c.iou ?? 0]));
  const m = slam?.metrics();
  const st = ex.status;
  const r2 = (v, d) => (Number.isFinite(v) ? +v.toFixed(d) : '');
  return {
    config: cfgName, strategy, seed, finished: st.state === 'complete' ? 1 : 0, sim_time_s: r2(t, 0), coverage_pct: r2(st.coverage * 100, 1), distance_m: r2(st.travelled, 0),
    contact_episodes: contactEpisodes, contact_s: r2(contactS, 2), min_clearance_m: r2(minGap, 2), slow_s: r2(lv.slow, 1), stop_s: r2(lv.stop, 1),
    ghost_cells: ghost, ghost_cells_adj: ghostAdj,
    seg_accuracy_pct: r2(seg.accuracy * 100, 1), seg_miou_pct: r2(seg.meanIoU * 100, 1), iou_floor: r2(iou.floor, 2), iou_ceiling: r2(iou.ceiling, 2), iou_wall: r2(iou.wall, 2), iou_object: r2(iou.object, 2), cloud_points: hits.x.length,
    ate_odom_m: m ? r2(m.ateOdom, 2) : '', ate_slam_m: m ? r2(m.ate, 2) : '', rpe10s_odom_m: m ? r2(m.rpeOdom, 3) : '', rpe10s_slam_m: m ? r2(m.rpe, 3) : '', loop_closures: m ? m.loopClosures : '',
    wall_clock_s: r2((Date.now() - t0) / 1000, 0),
  };
}

// run list: the four configurations with the default (balanced) strategy, then nearest / large for `full`
const plan = [...configNames.map((c) => ({ cfgName: c, strategy: 'balanced' })), ...extraStrategies.map((s) => ({ cfgName: 'full', strategy: s }))];
const rows = [];
for (const { cfgName, strategy } of plan) for (const seed of seeds) {
  const row = runOne(cfgName, CONFIGS[cfgName], strategy, seed);
  rows.push(row);
  console.log(JSON.stringify(row));
}

const cols = Object.keys(rows[0]);
fs.mkdirSync(path.dirname(out), { recursive: true });
fs.writeFileSync(out + '.csv', [cols.join(','), ...rows.map((r) => cols.map((c) => r[c]).join(','))].join('\n') + '\n');
const METRICS = ['finished', 'sim_time_s', 'coverage_pct', 'distance_m', 'contact_episodes', 'contact_s', 'min_clearance_m', 'slow_s', 'stop_s', 'ghost_cells', 'ghost_cells_adj', 'seg_accuracy_pct', 'seg_miou_pct', 'ate_odom_m', 'ate_slam_m', 'rpe10s_odom_m', 'rpe10s_slam_m'];
const stat = (list, k) => {
  const v = list.map((r) => r[k]).filter((x) => x !== '');
  if (!v.length) return null;
  const mean = v.reduce((a, b) => a + b, 0) / v.length, sd = v.length > 1 ? Math.sqrt(v.reduce((a, b) => a + (b - mean) ** 2, 0) / (v.length - 1)) : 0;
  return { mean: +mean.toFixed(3), std: +sd.toFixed(3), min: Math.min(...v), max: Math.max(...v) };
};
const groups = plan.map(({ cfgName, strategy }) => ({ key: `${cfgName}${strategy === 'balanced' ? '' : '/' + strategy}`, cfgName, strategy }));
const summary = groups.map((g) => {
  const list = rows.filter((r) => r.config === g.cfgName && r.strategy === g.strategy);
  return { group: g.key, config: g.cfgName, strategy: g.strategy, n: list.length, metrics: Object.fromEntries(METRICS.map((k) => [k, stat(list, k)])) };
});
fs.writeFileSync(out + '_summary.json', JSON.stringify({ seeds, maxSimSeconds: maxT, slam: useSlam, configs: CONFIGS, strategies: STRATEGIES, fleetPhaseSeconds: FLEET_PHASE_S, robotRadius: ROBOT_R, summary }, null, 2));

const f = (s, k, d = 1) => (s.metrics[k] ? `${s.metrics[k].mean.toFixed(d)} ± ${s.metrics[k].std.toFixed(d)}` : '-');
const table = (title, cs, ss) => [`### ${title}`, '', `| group | ${cs.map((c) => c[0]).join(' | ')} |`, `|---|${cs.map(() => '---').join('|')}|`, ...ss.map((s) => `| ${s.group} | ${cs.map((c) => f(s, c[1], c[2])).join(' | ')} |`), ''];
const md = [
  '# Warehouse evaluation', '',
  `Seeds ${seeds.join(', ')}; sim-time cap ${maxT} s; mean ± sample std over seeds (n=${seeds.length}). Seed k = LiDAR noise seed AND fleet start phase (k-1)*${FLEET_PHASE_S} s (the fleet itself is deterministic).`,
  'Robot pose is GROUND TRUTH (the controller drives the true pose); SLAM runs in shadow mode on the driven trajectory with simulated odometry noise and does not feed back into control.',
  `Contacts: robot circle r=${ROBOT_R} m vs each mover's oriented collider box (gap <= 0); episodes = rising edges, per agent. Min clearance is the smallest gap over the whole run (negative = penetration).`,
  'Ghost cells: occupancy-grid cells OCC at the end that are free in the static ground truth (strict), and the same but only counting cells farther than 0.3 m from every static obstacle footprint and from the permanently standing station workers (adj; removes rasterisation artefacts such as thin walls with no cell centre inside them).',
  'Segmentation classes: floor, ceiling (id "ceiling"), wall (wall/fence/office), object (everything else incl. people/vehicles), scored on the voxel-deduplicated final point cloud (movers filtered out when the map filter is on).', '',
  ...table('Exploration and safety', [['finished (of runs)', 'finished', 2], ['time [s]', 'sim_time_s', 0], ['coverage [%]', 'coverage_pct', 1], ['distance [m]', 'distance_m', 0], ['contact episodes', 'contact_episodes', 1], ['contact time [s]', 'contact_s', 1], ['min clearance [m]', 'min_clearance_m', 2], ['SLOW [s]', 'slow_s', 0], ['STOP [s]', 'stop_s', 0]], summary),
  ...table('Map quality', [['ghost cells (strict)', 'ghost_cells', 0], ['ghost cells (adj)', 'ghost_cells_adj', 0], ['seg accuracy [%]', 'seg_accuracy_pct', 1], ['seg mIoU [%]', 'seg_miou_pct', 1]], summary),
  ...(useSlam ? table('Shadow SLAM (configuration rows only; not run for the nearest/large strategy rows)', [['ATE odom [m]', 'ate_odom_m', 2], ['ATE SLAM [m]', 'ate_slam_m', 2], ['RPE 10 s odom [m]', 'rpe10s_odom_m', 3], ['RPE 10 s SLAM [m]', 'rpe10s_slam_m', 3]], summary) : []),
];
const notes = out + '_interpretation.md';
if (fs.existsSync(notes)) md.push('## Interpretation', '', fs.readFileSync(notes, 'utf8').trim(), '');
fs.writeFileSync(out + '.md', md.join('\n'));
console.log(`\nwritten ${out}.csv, ${out}_summary.json, ${out}.md`);
