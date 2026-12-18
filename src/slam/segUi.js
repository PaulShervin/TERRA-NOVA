// Shared helper for running ML vs Geometric segmentation and formatting hardware + quality metrics across all 3 environments.
import { segmentPoints, evaluateSegmentation } from './Segmenter.js';
import { segmentPointsML, MODEL_INFO } from './MlSegmenter.js';
import { captureBaseline, detectChanges } from './ChangeDetector.js';
import { querySpatialRegion } from './SpatialQuery.js';
import { fuseLidarAndCamera } from './SensorFusion.js';

export function runLiveSegmentation(mapper, { method = 'ml', floorAt = null } = {}) {
  const hs = mapper.hitStore;
  const n = hs?.x?.length ?? 0;
  if (n < 500) return { ok: false, text: 'Not enough map yet - let the robot explore first.' };

  const pts = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) { pts[3 * i] = hs.x[i]; pts[3 * i + 1] = hs.y[i]; pts[3 * i + 2] = hs.z[i]; }
  const vps = new Float32Array(mapper.trajectory.length * 3);
  mapper.trajectory.forEach((q, i) => {
    vps[3 * i] = q.x;
    vps[3 * i + 1] = q.y;
    vps[3 * i + 2] = floorAt ? (floorAt(q.x, q.y) ?? 0) + 1 : (q.z ?? 1);
  });
  const truth = Uint8Array.from(hs.cat);

  const tGeo0 = performance.now();
  const geo = segmentPoints(pts, { viewpoints: vps });
  const geoMs = performance.now() - tGeo0;
  const geoEv = evaluateSegmentation(geo.labels, truth);

  if (method === 'geo') {
    const lines = geoEv.perClass.map((c) => `${c.name.padEnd(8)} IoU ${((c.iou ?? 0) * 100).toFixed(0)}%`);
    const hz = geoMs > 0 ? (1000 / geoMs).toFixed(1) : '0';
    return {
      ok: true, pts, labels: geo.labels, ev: geoEv,
      metrics: { method: 'geo', totalMs: geoMs, inferMs: geoMs, throughputHz: Number(hz), voxels: geo.voxels, points: n },
      text: [
        `Geometric PCA (baseline) · ${n} pts (${geo.voxels} vox)`,
        `acc ${(geoEv.accuracy * 100).toFixed(1)}% · mIoU ${(geoEv.meanIoU * 100).toFixed(1)}%`,
        `latency ${geoMs.toFixed(1)} ms (${hz} Hz)`,
        ...lines,
      ].join('\n'),
    };
  }

  const ml = segmentPointsML(pts, { viewpoints: vps });
  const mlEv = evaluateSegmentation(ml.labels, truth);
  const dAcc = (mlEv.accuracy - geoEv.accuracy) * 100;
  const dMiou = (mlEv.meanIoU - geoEv.meanIoU) * 100;
  const sign = (v) => (v >= 0 ? `+${v.toFixed(1)}` : v.toFixed(1));
  const lines = mlEv.perClass.map((c) => `${c.name.padEnd(8)} IoU ${((c.iou ?? 0) * 100).toFixed(0)}%`);

  return {
    ok: true, pts, labels: ml.labels, ev: mlEv, baselineEv: geoEv,
    metrics: { method: 'ml', ...ml.metrics, voxels: ml.voxels, points: n },
    text: [
      `${MODEL_INFO.name} (${(MODEL_INFO.params / 1000).toFixed(1)}k params, ONNX-ready)`,
      `acc ${(mlEv.accuracy * 100).toFixed(1)}% (${sign(dAcc)}%) · mIoU ${(mlEv.meanIoU * 100).toFixed(1)}% (${sign(dMiou)}%)`,
      `infer ${ml.metrics.inferMs.toFixed(1)} ms · total ${ml.metrics.totalMs.toFixed(1)} ms (${ml.metrics.throughputHz} Hz)`,
      `${n} pts · ${ml.voxels} vox · ${(ml.metrics.pointsPerSec / 1000).toFixed(0)}k pts/s`,
      ...lines,
    ].join('\n'),
  };
}

export function createDigitalTwinTools(mapper, getPose, opts = {}) {
  let baseline = null;
  let lastLabels = null;
  return {
    segment(method = 'ml') {
      const res = runLiveSegmentation(mapper, { method, floorAt: opts.floorAt });
      if (res.ok) lastLabels = res.labels;
      return res;
    },
    saveBaseline() {
      if ((mapper.hitStore?.x?.length ?? 0) < 200) return { ok: false, text: 'Not enough map points yet.' };
      baseline = captureBaseline(mapper.hitStore, mapper.simTime);
      return { ok: true, text: `Baseline saved: ${baseline.map.size} voxels (${baseline.points} pts at ${mapper.simTime.toFixed(0)}s)` };
    },
    detectChanges() {
      return detectChanges(mapper.hitStore, baseline);
    },
    queryNearRobot(radius = 6) {
      const p = getPose?.() ?? { x: 0, y: 0 };
      return querySpatialRegion(mapper, { x: p.x, y: p.y, radius, labels: lastLabels });
    },
    fuseCamera() {
      const p = getPose?.() ?? { x: 0, y: 0, yaw: 0 };
      return fuseLidarAndCamera(mapper.hitStore, p, { labels: lastLabels });
    },
  };
}
