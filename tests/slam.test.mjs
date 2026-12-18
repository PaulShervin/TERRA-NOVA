import { test } from 'node:test';
import assert from 'node:assert/strict';
import { wrap, compose, between, createRng } from '../src/slam/se2.js';
import { optimizePoseGraph, graphError } from '../src/slam/PoseGraph.js';
import { segmentPointsML, MODEL_INFO } from '../src/slam/MlSegmenter.js';
import { evaluateSegmentation } from '../src/slam/Segmenter.js';
import { captureBaseline, detectChanges } from '../src/slam/ChangeDetector.js';
import { querySpatialRegion } from '../src/slam/SpatialQuery.js';
import { fuseLidarAndCamera } from '../src/slam/SensorFusion.js';

const near = (a, b, eps = 1e-9) => assert.ok(Math.abs(a - b) <= eps, `${a} != ${b}`);

test('wrap maps angles into [-pi, pi]', () => {
  near(wrap(3 * Math.PI), Math.PI);
  near(wrap(-3 * Math.PI / 2), Math.PI / 2);
  near(wrap(0.3), 0.3);
});

test('compose and between are inverses', () => {
  const a = [1, 2, 0.7], b = [4, -1, -2.9];
  const rel = between(a, b);
  const back = compose(a, rel);
  near(back[0], b[0]); near(back[1], b[1]); near(wrap(back[2] - b[2]), 0);
  const id = between(a, a);
  near(id[0], 0); near(id[1], 0); near(id[2], 0);
});

test('compose follows ROS convention: forward step at yaw 90 deg moves +y', () => {
  const p = compose([0, 0, Math.PI / 2], [1, 0, 0]);
  near(p[0], 0); near(p[1], 1); near(p[2], Math.PI / 2);
});

test('createRng is seeded and deterministic', () => {
  const a = createRng(5), b = createRng(5), c = createRng(6);
  const sa = [a.uniform(), a.gauss()], sb = [b.uniform(), b.gauss()];
  assert.deepEqual(sa, sb);
  assert.notEqual(c.uniform(), createRng(5).uniform());
});

test('pose graph with a loop closure pulls a drifting square back and lowers the error', () => {
  // ground truth: unit-step square loop (4 sides x 5 steps), 20 edges + closure back to node 0
  const step = [1, 0, 0], turn = [1, 0, Math.PI / 2];
  const truth = [[0, 0, 0]];
  const rel = [];
  for (let k = 0; k < 20; k++) { const r = (k + 1) % 5 === 0 ? turn : step; rel.push(r); truth.push(compose(truth[k], r)); }
  // drifting odometry: every step over-rotates a little and over-translates
  const drifted = [[0, 0, 0]];
  for (let k = 0; k < 20; k++) drifted.push(compose(drifted[k], [rel[k][0] * 1.02, rel[k][1], rel[k][2] + 0.01]));
  const info = [100, 100, 100];
  const edges = [];
  for (let k = 0; k < 20; k++) edges.push({ i: k, j: k + 1, z: rel[k], info });
  edges.push({ i: 20, j: 0, z: between(truth[20], truth[0]), info: [1000, 1000, 1000] }); // truth[20] returns to the origin
  const before = graphError(drifted, edges);
  const out = optimizePoseGraph(drifted, edges, { iterations: 15 });
  const after = graphError(out, edges);
  assert.ok(after < before * 0.1, `error ${before.toFixed(3)} -> ${after.toFixed(3)}`);
  out[0].forEach((v) => near(v, 0, 1e-6)); // anchor stays fixed
  const endGap = Math.hypot(out[20][0] - out[0][0], out[20][1] - out[0][1]);
  const driftGap = Math.hypot(drifted[20][0], drifted[20][1]);
  assert.ok(endGap < driftGap, `loop gap ${driftGap.toFixed(2)} -> ${endGap.toFixed(2)}`);
  assert.equal(out.length, drifted.length);
});

test('a consistent graph is a fixed point', () => {
  const poses = [[0, 0, 0], [1, 0, 0], [2, 1, 0.5]];
  const edges = [0, 1].map((i) => ({ i, j: i + 1, z: between(poses[i], poses[i + 1]), info: [10, 10, 10] }));
  assert.ok(graphError(poses, edges) < 1e-18);
  const out = optimizePoseGraph(poses, edges);
  out.forEach((p, i) => p.forEach((v, c) => near(v, poses[i][c], 1e-6)));
});

test('segmentPointsML classifies synthetic floor + wall points and reports hardware metrics', () => {
  const pts = [];
  const truth = [];
  for (let x = -3; x <= 3; x += 0.25) for (let y = -3; y <= 3; y += 0.25) {
    pts.push(x, y, 0);
    truth.push(0);
  }
  for (let y = -3; y <= 3; y += 0.25) for (let z = 0.3; z <= 2.4; z += 0.25) {
    pts.push(3.2, y, z);
    truth.push(2);
  }
  const vps = Float32Array.from([0, 0, 1]);
  const res = segmentPointsML(Float32Array.from(pts), { viewpoints: vps, minNeighbours: 4 });
  assert.equal(res.labels.length, truth.length);
  assert.ok(res.validVoxels > 0);
  assert.equal(res.metrics.params, MODEL_INFO.params);
  assert.ok(Number.isFinite(res.metrics.inferMs) && res.metrics.inferMs >= 0);
  assert.ok(Number.isFinite(res.metrics.throughputHz) && res.metrics.throughputHz > 0);
  const ev = evaluateSegmentation(res.labels, Uint8Array.from(truth));
  assert.ok(ev.accuracy >= 0.70, `expected >=70% accuracy on synthetic floor+wall, got ${(ev.accuracy * 100).toFixed(1)}%`);
});

test('ChangeDetector detects added obstacle cluster and SpatialQuery counts points by class', () => {
  const baseStore = { x: [0, 1, 2, 0, 1], y: [0, 0, 0, 1, 1], z: [0, 0, 0, 0, 0], cat: [0, 0, 0, 0, 0] };
  const base = captureBaseline(baseStore, 10);
  const curStore = {
    x: [...baseStore.x, 3.0, 3.1, 3.2, 3.0, 3.1],
    y: [...baseStore.y, 0.0, 0.0, 0.0, 0.4, 0.4],
    z: [...baseStore.z, 0.5, 0.5, 0.5, 0.9, 0.9],
    cat: [...baseStore.cat, 3, 3, 3, 3, 3],
  };
  const diff = detectChanges(curStore, base, { minClusterVoxels: 2 });
  assert.equal(diff.ok, true);
  assert.ok(diff.addedVoxels >= 2 && diff.addedClusters >= 1);

  const q = querySpatialRegion({ hitStore: curStore, grid: null }, { x: 1.5, y: 0.2, radius: 3 });
  assert.equal(q.ok, true);
  assert.equal(q.totalPts, curStore.x.length);
  assert.equal(q.byClass.floor, 5);
  assert.equal(q.byClass.object, 5);

  const f = fuseLidarAndCamera({ x: [4, -4], y: [0, 0], z: [0.5, 0.5], cat: [3, 3], rawCat: ['rack', 'pillar'] }, { x: 0, y: 0, yaw: 0 });
  assert.equal(f.ok, true);
  assert.equal(f.inCam, 1);
  assert.equal(f.lidarOnly, 1);
  assert.equal(f.assets.rack, 1);
});
