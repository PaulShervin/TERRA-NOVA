// Automated 3D structural change detection between a saved baseline map snapshot and the live hitStore.
// Uses 0.35 m voxel hashing with a 1-voxel (3x3x3) tolerance to ignore 2 cm LiDAR range noise.

const VOXEL = 0.35;
const keyOf = (i, j, k) => ((i + 512) * 1024 + (j + 512)) * 1024 + (k + 512);
const toIdx = (x, y, z, v = VOXEL) => [Math.floor(x / v), Math.floor(y / v), Math.floor(z / v)];

function voxelize(hitStore, voxelSize = VOXEL) {
  const n = hitStore?.x?.length ?? 0;
  const map = new Map();
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (let p = 0; p < n; p++) {
    const x = hitStore.x[p], y = hitStore.y[p], z = hitStore.z[p];
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
    const [i, j, k] = toIdx(x, y, z, voxelSize);
    const key = keyOf(i, j, k);
    if (!map.has(key)) map.set(key, { i, j, k, key, x, y, z, cat: hitStore.cat[p] });
  }
  return { map, bounds: { minX, maxX, minY, maxY }, points: n };
}

function hasNear(map, i, j, k) {
  for (let a = -1; a <= 1; a++) {
    for (let b = -1; b <= 1; b++) {
      for (let c = -1; c <= 1; c++) {
        if (map.has(keyOf(i + a, j + b, k + c))) return true;
      }
    }
  }
  return false;
}

function countClusters(voxels, minClusterVoxels) {
  const lookup = new Map(voxels.map((v) => [v.key, v]));
  const seen = new Set();
  let clusters = 0;
  for (const start of voxels) {
    if (seen.has(start.key)) continue;
    const q = [start];
    seen.add(start.key);
    for (let idx = 0; idx < q.length; idx++) {
      const u = q[idx];
      for (let a = -1; a <= 1; a++) {
        for (let b = -1; b <= 1; b++) {
          for (let c = -1; c <= 1; c++) {
            const nb = lookup.get(keyOf(u.i + a, u.j + b, u.k + c));
            if (nb && !seen.has(nb.key)) { seen.add(nb.key); q.push(nb); }
          }
        }
      }
    }
    if (q.length >= minClusterVoxels) clusters++;
  }
  return clusters;
}

export function captureBaseline(hitStore, simTime = 0) {
  const v = voxelize(hitStore);
  return { ...v, simTime, capturedAt: Date.now() };
}

export function detectChanges(hitStore, baseline, { minClusterVoxels = 3 } = {}) {
  if (!baseline || !baseline.map.size) return { ok: false, text: 'Save a baseline map first.' };
  const t0 = performance.now();
  const cur = voxelize(hitStore);
  if (!cur.map.size) return { ok: false, text: 'No live map points yet.' };

  const added = [], removed = [];
  let unchanged = 0;

  for (const v of cur.map.values()) {
    if (hasNear(baseline.map, v.i, v.j, v.k)) unchanged++;
    else added.push(v);
  }
  for (const v of baseline.map.values()) {
    if (v.x < cur.bounds.minX || v.x > cur.bounds.maxX || v.y < cur.bounds.minY || v.y > cur.bounds.maxY) continue;
    if (!hasNear(cur.map, v.i, v.j, v.k)) removed.push(v);
  }

  const addedClusters = countClusters(added, minClusterVoxels);
  const removedClusters = countClusters(removed, minClusterVoxels);
  const total = unchanged + added.length + removed.length;
  const changePct = total > 0 ? ((added.length + removed.length) / total) * 100 : 0;
  const latencyMs = performance.now() - t0;

  return {
    ok: true,
    addedVoxels: added.length,
    removedVoxels: removed.length,
    unchangedVoxels: unchanged,
    addedClusters,
    removedClusters,
    changePct,
    latencyMs,
    text: [
      `3D Change Detection (${latencyMs.toFixed(1)} ms)`,
      `unchanged: ${unchanged} vox · changed: ${changePct.toFixed(1)}%`,
      `+added: ${added.length} vox (${addedClusters} clusters)`,
      `-removed: ${removed.length} vox (${removedClusters} clusters)`,
    ].join('\n'),
  };
}
