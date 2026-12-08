import { test, before } from 'node:test';
import assert from 'node:assert/strict';
import { buildWarehouseLayout } from '../src/warehouse/layout/index.js';
import { buildLayout } from '../src/layout/index.js';
import { buildColliders } from '../src/sensing/Colliders.js';
import { GEOMETRY_FACTORY } from '../src/models/geometries.js';
import { WAREHOUSE_COMPOSITES } from '../src/warehouse/models/index.js';
import { crusher, generator, mill, conveyor, pump } from '../src/models/machinery.js';
import { fence, rack, platform, stairs, workbench } from '../src/models/structures.js';
import { AMR_ROUTES, FORKLIFT_ROUTES, WALKER_ROUTES, STATION_WORKERS, ARM_CELLS } from '../src/warehouse/fleet/routes.js';
import { buildMaterialTable } from './helpers/stubs.mjs';

// Same registry IndustrialObjects.js builds internally (it is not exported).
const BASE_COMPOSITES = { crusher, generator, mill, conveyor, pump, fence, rack, platform, stairs, workbench };
const known = new Set([...Object.keys(GEOMETRY_FACTORY), ...Object.keys(BASE_COMPOSITES), ...Object.keys(WAREHOUSE_COMPOSITES)]);

let L, world;
before(() => { L = buildWarehouseLayout(); world = buildColliders(L); });

test('no duplicate object ids; layout is deterministic across rebuilds', () => {
  const ids = L.objects.map((o) => o.id);
  assert.equal(new Set(ids).size, ids.length);
  assert.ok(ids.length > 100);
  assert.deepEqual(buildWarehouseLayout().objects.map((o) => o.id), ids);
});

test('industrial layout also has unique ids and known models', () => {
  const I = buildLayout();
  const ids = I.objects.map((o) => o.id);
  assert.equal(new Set(ids).size, ids.length);
  const missing = [...new Set(I.objects.map((o) => o.model))].filter((m) => !known.has(m));
  assert.deepEqual(missing, []);
});

test('every warehouse model is resolvable (geometry factory or composite)', () => {
  const missing = [...new Set(L.objects.map((o) => o.model))].filter((m) => !known.has(m));
  assert.deepEqual(missing, []);
});

test('every material key used by the layout exists in the material table', async () => {
  const mats = await buildMaterialTable();
  assert.ok(Object.keys(mats).length > 50);
  const used = [...new Set(L.objects.map((o) => o.material).filter((m) => m != null))];
  const missing = used.filter((k) => !(k in mats));
  assert.deepEqual(missing, []);
});

test('objects are well-formed: finite positions and positive sizes', () => {
  for (const o of L.objects) {
    assert.ok(o.position.length === 3 && o.position.every(Number.isFinite), `${o.id} position`);
    assert.ok(o.size.length === 3 && o.size.every((v) => Number.isFinite(v) && v > 0), `${o.id} size`);
  }
});

test('every fleet route waypoint lies inside the layout bounds', () => {
  const B = L.meta.bounds;
  const inside = (x, y) => x >= B.xMin && x <= B.xMax && y >= B.yMin && y <= B.yMax;
  for (const r of [...AMR_ROUTES, ...FORKLIFT_ROUTES, ...WALKER_ROUTES]) {
    assert.ok(r.wps.length >= 2, `${r.id} has waypoints`);
    for (const w of r.wps) assert.ok(inside(w.x, w.y), `${r.id} waypoint (${w.x}, ${w.y}) outside`);
  }
  for (const [x, y] of L.navPath) assert.ok(inside(x, y), `navPath (${x}, ${y})`);
  for (const [x, y] of STATION_WORKERS) assert.ok(inside(x, y));
  for (const c of ARM_CELLS) for (const p of [c.base, c.pick, c.pallet]) assert.ok(inside(p[0], p[1]), `${c.id}`);
  const ids = [...AMR_ROUTES, ...FORKLIFT_ROUTES, ...WALKER_ROUTES].map((r) => r.id);
  assert.equal(new Set(ids).size, ids.length, 'unique route ids');
});

function collides(x, y, r) {
  for (const it of world.items) {
    if (it.z1 < 0.05 || it.z0 > 1.6) continue;
    if (x < it.x0 - r || x > it.x1 + r || y < it.y0 - r || y > it.y1 + r) continue;
    if (it.t === 'b') {
      const lx = it.c * (x - it.cx) + it.s * (y - it.cy), ly = -it.s * (x - it.cx) + it.c * (y - it.cy);
      if (Math.hypot(Math.max(Math.abs(lx) - it.hx, 0), Math.max(Math.abs(ly) - it.hy, 0)) < r) return it.id;
    } else if (Math.hypot(x - it.cx, y - it.cy) < it.r + r) return it.id;
  }
  return null;
}

test('robot spawn is not in collision and the control probe detects a wall', () => {
  const [x, y] = L.robot.spawn;
  assert.equal(collides(x, y, L.robot.radius), null);
  assert.ok(collides(L.meta.bounds.xMin + 0.1, 0, 0.5), 'probe sanity: a wall cell collides');
});

test('AMR lane waypoints are free for a 0.45 m robot', () => {
  for (const r of AMR_ROUTES) for (const w of r.wps) assert.equal(collides(w.x, w.y, 0.45), null, `${r.id} (${w.x}, ${w.y})`);
});
