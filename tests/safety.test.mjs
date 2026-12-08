import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createSafety, SAFETY_CFG } from '../src/safety/Safety.js';

const DT = 0.1;
const mover = (id, x, y, cat = 'person') => ({ id, cat, dyn: true, cx: x, cy: y, hx: 0.4, hy: 0.4, c: 1, s: 0 });
const hitsFor = (it) => [[it.cx, it.cy, 1, it.cat, it.id], [it.cx + 0.1, it.cy, 1, it.cat, it.id]];
const worldOf = (...items) => ({ items });

/** Advance the simulation: items move with (vx, vy); the safety layer observes every DT. Returns per-step records. */
function run(safety, items, vel, pose, seconds, t0 = 0) {
  const world = worldOf(...items);
  const lookup = safety.dynLookup(world);
  const log = [];
  const steps = Math.round(seconds / DT);
  for (let k = 0; k <= steps; k++) {
    const t = t0 + k * DT;
    safety.observe(t, items.flatMap(hitsFor), pose, lookup);
    log.push({ t, level: safety.state.level, threat: safety.state.threat, scale: safety.state.scale });
    for (const it of items) { const v = vel[it.id] ?? [0, 0]; it.cx += v[0] * DT; it.cy += v[1] * DT; }
  }
  return log;
}

test('head-on mover escalates clear -> slow -> stop with sensible TTC', () => {
  const sf = createSafety();
  const m = mover('p1', 12, 0);
  const log = run(sf, [m], { p1: [-1.0, 0] }, { x: 0, y: 0, yaw: 0, v: 0 }, 12);
  const levels = log.map((l) => l.level);
  const rank = { clear: 0, slow: 1, stop: 2 };
  const firstSlow = levels.indexOf('slow'), firstStop = levels.indexOf('stop');
  assert.ok(firstSlow > 0, 'starts clear, then slows');
  assert.ok(firstStop > firstSlow, 'stop follows slow');
  for (let i = 1; i < levels.length; i++) assert.ok(rank[levels[i]] >= rank[levels[i - 1]], `no flicker down at step ${i}`);
  const slow = log[firstSlow];
  assert.ok(slow.threat.tMin >= SAFETY_CFG.stopTtc - 1e-6 && slow.threat.tMin <= SAFETY_CFG.horizon + 1e-6, `slow ttc ${slow.threat.tMin} in [1.2, 3]`);
  assert.equal(slow.scale, SAFETY_CFG.slowScale);
  assert.equal(log[firstStop].scale, 0);
  assert.ok(log[firstStop].threat.tMin < SAFETY_CFG.stopTtc || log[firstStop].threat.why === 'inside stop zone');
  assert.ok(log[firstStop].threat.track.moving, 'threat is a confirmed mover');
});

test('mover passing safely to the side stays clear', () => {
  const sf = createSafety();
  const m = mover('p2', 8, 6);
  const log = run(sf, [m], { p2: [-1.2, 0] }, { x: 0, y: 0, yaw: 0, v: 0 }, 14);
  assert.ok(log.every((l) => l.level === 'clear'), `levels: ${[...new Set(log.map((l) => l.level))]}`);
  assert.equal(sf.state.scale, 1);
  assert.ok(sf.tracks.get('p2').moving);
});

test('mover behind the robot and moving away does not slow it', () => {
  const sf = createSafety();
  const m = mover('p3', -2.5, 0);
  const log = run(sf, [m], { p3: [-1.0, 0] }, { x: 0, y: 0, yaw: 0, v: 0 }, 5);
  assert.ok(log.every((l) => l.level === 'clear'));
});

test('stationary object becomes static after confirmAge and is not filtered; mover is', () => {
  const sf = createSafety();
  const still = mover('box1', 10, -6, 'vehicle');
  const walker = mover('p4', 10, 6);
  const items = [still, walker];
  const pose = { x: 0, y: 0, yaw: Math.PI, v: 0 }; // facing away so nothing triggers
  run(sf, items, { p4: [0, -1.0] }, pose, 0.5);
  assert.equal(sf.tracks.get('box1').state, 'new', 'held out of the map while unconfirmed');
  const rays = [{ hit: true, cat: 'vehicle', id: 'box1' }, { hit: true, cat: 'person', id: 'p4' }, { hit: true, cat: 'wall', id: 'w' }, { hit: false, cat: null, id: null }];
  const hitsArr = [[1, 1, 1, 'vehicle', 'box1'], [1, 1, 1, 'person', 'p4'], [1, 1, 1, 'wall', 'w']];
  let f = sf.filterScan(rays, hitsArr);
  assert.equal(f.rays[0].hit, false, 'unconfirmed object excluded');

  run(sf, items, { p4: [0, -1.0] }, pose, 2.0, 0.6); // total age > confirmAge
  assert.equal(sf.tracks.get('box1').state, 'static');
  assert.equal(sf.tracks.get('p4').state, 'moving');
  f = sf.filterScan(rays, hitsArr);
  assert.equal(f.rays[0].hit, true, 'static object stays in the map');
  assert.equal(f.rays[1].hit, false, 'mover filtered');
  assert.equal(f.rays[2].hit, true, 'non-dynamic category untouched');
  assert.deepEqual(f.hits.map((h) => h[4]), ['box1', 'w']);
  assert.equal(sf.state.excludedPoints, 1);
  assert.equal(sf.state.integratedPoints, 1);
  assert.equal(rays[1].hit, true, 'input rays are not mutated');
});

test('filter toggle disables map filtering but keeps tracking', () => {
  const sf = createSafety();
  const walker = mover('p5', 10, 6);
  run(sf, [walker], { p5: [0, -1.0] }, { x: 0, y: 0, yaw: Math.PI, v: 0 }, 2);
  const rays = [{ hit: true, cat: 'person', id: 'p5' }];
  const hitsArr = [[1, 1, 1, 'person', 'p5']];
  assert.equal(sf.filterScan(rays, hitsArr).rays[0].hit, false);
  sf.state.filter = false;
  const f = sf.filterScan(rays, hitsArr);
  assert.equal(f.rays[0].hit, true);
  assert.equal(f.hits.length, 1);
  assert.equal(sf.tracks.size, 1);
});

test('enabled=false forces clear even on a collision course; re-enabling restores it', () => {
  const sf = createSafety();
  sf.state.enabled = false;
  const m = mover('p6', 3, 0);
  const log = run(sf, [m], { p6: [-1.0, 0] }, { x: 0, y: 0, yaw: 0, v: 0 }, 3);
  assert.ok(log.every((l) => l.level === 'clear' && l.scale === 1 && l.threat === null));
  sf.state.enabled = true;
  const m2 = mover('p6', 2, 0);
  const log2 = run(sf, [m2], { p6: [-1.0, 0] }, { x: 0, y: 0, yaw: 0, v: 0 }, 1, 10);
  assert.equal(log2.at(-1).level, 'stop');
});

test('single-hit detections are ignored and stale tracks expire; reset clears', () => {
  const sf = createSafety();
  const m = mover('p7', 5, 0);
  const lookup = sf.dynLookup(worldOf(m));
  sf.observe(0, [[5, 0, 1, 'person', 'p7']], { x: 0, y: 0, yaw: 0, v: 0 }, lookup);
  assert.equal(sf.tracks.size, 0, 'needs >= 2 hits');
  sf.observe(0.1, hitsFor(m), { x: 0, y: 0, yaw: 0, v: 0 }, lookup);
  assert.equal(sf.tracks.size, 1);
  sf.observe(2.0, [], { x: 0, y: 0, yaw: 0, v: 0 }, lookup);
  assert.equal(sf.tracks.size, 0, 'dropped after 1.5 s unseen');
  sf.observe(2.1, hitsFor(m), { x: 0, y: 0, yaw: 0, v: 0 }, lookup);
  sf.reset();
  assert.equal(sf.tracks.size, 0);
  assert.equal(sf.state.level, 'clear');
});
