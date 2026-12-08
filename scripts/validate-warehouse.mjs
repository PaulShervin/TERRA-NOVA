// Headless checks for the warehouse: solid-object overlaps, robot reachability, and clearance of every fleet lane.
// Usage: node scripts/validate-warehouse.mjs
import { buildWarehouseLayout } from '../src/warehouse/layout/index.js';
import { buildColliders } from '../src/sensing/Colliders.js';
import { createOccupancyGrid, buildTruthFree } from '../src/mapping/OccupancyGrid.js';
import { AMR_ROUTES, FORKLIFT_ROUTES, WALKER_ROUTES, ARM_CELLS } from '../src/warehouse/fleet/routes.js';

const L = buildWarehouseLayout();
const world = buildColliders(L);
let failed = false;

// ---- 1. overlaps between static solids (AABB of the collider boxes, z ranges must intersect) ----
const solids = world.items.filter((i) => i.z0 < 2.5);
const overlaps = [];
const aabb = (i) => [i.x0, i.x1, i.y0, i.y1, i.z0, i.z1];
for (let a = 0; a < solids.length; a++) for (let b = a + 1; b < solids.length; b++) {
  const A = solids[a], B = solids[b];
  if (A.id === B.id) continue;
  if ((A.cat === 'wall' && B.cat === 'wall') || (A.cat === 'conveyor' && B.cat === 'conveyor')) continue;
  const [ax0, ax1, ay0, ay1, az0, az1] = aabb(A), [bx0, bx1, by0, by1, bz0, bz1] = aabb(B);
  const ox = Math.min(ax1, bx1) - Math.max(ax0, bx0), oy = Math.min(ay1, by1) - Math.max(ay0, by0), oz = Math.min(az1, bz1) - Math.max(az0, bz0);
  if (ox > 0.15 && oy > 0.15 && oz > 0.15) overlaps.push(`${A.id} <-> ${B.id} (${ox.toFixed(2)} x ${oy.toFixed(2)})`);
}
console.log(`objects ${L.objects.length}, collider items ${world.items.length}, overlaps ${overlaps.length}`);
overlaps.slice(0, 40).forEach((o) => console.log('  overlap', o));

// ---- 2. does a circle of radius r at (x,y) hit any static solid between z 0.05 and 1.6? ----
function hits(x, y, r) {
  for (const it of world.items) {
    if (it.z1 < 0.05 || it.z0 > 1.6) continue;
    if (x < it.x0 - r || x > it.x1 + r || y < it.y0 - r || y > it.y1 + r) continue;
    if (it.t === 'b') {
      const lx = it.c * (x - it.cx) + it.s * (y - it.cy), ly = -it.s * (x - it.cx) + it.c * (y - it.cy);
      const dx = Math.max(Math.abs(lx) - it.hx, 0), dy = Math.max(Math.abs(ly) - it.hy, 0);
      if (dx * dx + dy * dy < r * r) return it.id;
    } else if (Math.hypot(x - it.cx, y - it.cy) < it.r + r) return it.id;
  }
  return null;
}
function checkRoute(id, wps, r, label) {
  let bad = 0; const sample = [];
  for (let i = 0; i < wps.length; i++) {
    const p = wps[i], q = wps[(i + 1) % wps.length];
    const n = Math.max(1, Math.ceil(Math.hypot(q.x - p.x, q.y - p.y) / 0.1));
    for (let k = 0; k <= n; k++) {
      const h = hits(p.x + ((q.x - p.x) * k) / n, p.y + ((q.y - p.y) * k) / n, r);
      if (h) { bad++; if (sample.length < 2) sample.push(`${h}@(${(p.x + ((q.x - p.x) * k) / n).toFixed(1)},${(p.y + ((q.y - p.y) * k) / n).toFixed(1)})`); }
    }
  }
  console.log(`  ${label.padEnd(8)} ${id.padEnd(16)} r=${r} blocked samples: ${bad} ${sample.join(' ')}`);
  if (bad) failed = true;
}
console.log('lane clearance:');
AMR_ROUTES.forEach((r) => checkRoute(r.id, r.wps, 0.45, 'AMR'));
FORKLIFT_ROUTES.forEach((r) => checkRoute(r.id, r.wps, 0.8, 'forklift'));
WALKER_ROUTES.forEach((r) => checkRoute(r.id, r.wps, 0.3, 'walker'));
// forklifts pivot at every stop: check the larger swept radius there
for (const r of FORKLIFT_ROUTES) for (const wp of r.wps) { const h = hits(wp.x, wp.y, 1.45); if (h) { console.log(`  forklift pivot at (${wp.x},${wp.y}) hits ${h}`); failed = true; } }
for (const c of ARM_CELLS) { const h = hits(c.pick[0] + 0.0, c.pick[1], 0.0); void h; }

// ---- 3. reachability for the mapping robot (r = 0.5 m) ----
const res = 0.1;
const grid = createOccupancyGrid(L.meta.bounds, res);
const { truth } = buildTruthFree(grid, world);
const W = grid.W, H = grid.H, rr = Math.ceil(0.5 / res);
const inflated = new Uint8Array(W * H);
for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) {
  if (truth[j * W + i]) continue;
  for (let dj = -rr; dj <= rr; dj++) for (let di = -rr; di <= rr; di++) {
    if (di * di + dj * dj > rr * rr) continue;
    const ni = i + di, nj = j + dj;
    if (ni >= 0 && nj >= 0 && ni < W && nj < H) inflated[nj * W + ni] = 1;
  }
}
const cell = ([x, y]) => [Math.floor((x - L.meta.bounds.xMin) / res), Math.floor((y - L.meta.bounds.yMin) / res)];
const [si, sj] = cell(L.robot.spawn);
const seen = new Uint8Array(W * H); const q = [[si, sj]]; seen[sj * W + si] = 1;
if (inflated[sj * W + si]) { console.log('ERROR: spawn in collision'); failed = true; }
for (let n = 0; n < q.length; n++) {
  const [i, j] = q[n];
  for (const [di, dj] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
    const ni = i + di, nj = j + dj;
    if (ni < 0 || nj < 0 || ni >= W || nj >= H) continue;
    const k = nj * W + ni;
    if (seen[k] || inflated[k]) continue;
    seen[k] = 1; q.push([ni, nj]);
  }
}
const free = inflated.reduce((a, v) => a + (v ? 0 : 1), 0);
console.log(`robot reachable: ${(100 * q.length / free).toFixed(1)}% of ${free} free cells`);
const PROBES = { 'west strip': [-30, 2], 'dock apron W': [-20, -22], 'dock apron E': [22, -22], 'aisle A': [-20, -4], 'aisle B': [-5, 2], 'aisle C': [-20, 8],
  'cross aisle': [-13.5, 0], 'north lane': [-10, 13.6], 'sorter centre': [19, 3], 'cold room': [-32.5, 18], 'under mezzanine': [19, 18.5], 'east lane': [20, -11.9] };
for (const [name, p] of Object.entries(PROBES)) {
  const [i, j] = cell(p);
  const st = inflated[j * W + i] ? 'IN COLLISION' : seen[j * W + i] ? 'reachable' : 'UNREACHABLE';
  console.log(`  ${name.padEnd(18)} ${st}`);
  if (st !== 'reachable') failed = true;
}
const loop = [...L.navPath, L.navPath[0]];
let ph = 0;
for (let i = 1; i < loop.length; i++) {
  const [x0, y0] = loop[i - 1], [x1, y1] = loop[i]; const n = Math.ceil(Math.hypot(x1 - x0, y1 - y0) / 0.05);
  for (let k = 0; k <= n; k++) { const [ci, cj] = cell([x0 + ((x1 - x0) * k) / n, y0 + ((y1 - y0) * k) / n]); if (inflated[cj * W + ci]) ph++; }
}
console.log(`patrol loop samples in collision: ${ph}`);
if (ph) failed = true;
process.exit(failed || overlaps.length ? 1 : 0);
