// Interactive spatial querying over the live 3D point cloud (hitStore) + 2D OccupancyGrid.
// Supports radius queries around the robot or any (x, y) coordinate.
import { CLASSES } from './Segmenter.js';
import { FREE, OCC } from '../mapping/OccupancyGrid.js';

export function querySpatialRegion(mapper, { x = 0, y = 0, radius = 6, labels = null } = {}) {
  const hs = mapper?.hitStore;
  const n = hs?.x?.length ?? 0;
  if (!n) return { ok: false, text: 'No mapped points available yet.' };

  const t0 = performance.now();
  const r2 = radius * radius;
  const counts = [0, 0, 0, 0];
  let totalPts = 0, minZ = Infinity, maxZ = -Infinity, nearestObjDist = Infinity;

  for (let i = 0; i < n; i++) {
    const dx = hs.x[i] - x, dy = hs.y[i] - y;
    const d2 = dx * dx + dy * dy;
    if (d2 > r2) continue;
    totalPts++;
    const z = hs.z[i];
    if (z < minZ) minZ = z;
    if (z > maxZ) maxZ = z;
    const cls = labels && i < labels.length ? labels[i] : hs.cat[i];
    if (cls >= 0 && cls < 4) counts[cls]++;
    if (cls === 2 || cls === 3) {
      const d = Math.sqrt(d2);
      if (d < nearestObjDist) nearestObjDist = d;
    }
  }

  let freeCells = 0, occCells = 0, unkCells = 0;
  const grid = mapper.grid;
  if (grid && grid.toWorld) {
    const [gx0, gy0] = grid.toCell ? grid.toCell(x - radius, y - radius) : [0, 0];
    const [gx1, gy1] = grid.toCell ? grid.toCell(x + radius, y + radius) : [grid.W - 1, grid.H - 1];
    for (let j = Math.max(0, gy0); j <= Math.min(grid.H - 1, gy1); j++) {
      for (let i = Math.max(0, gx0); i <= Math.min(grid.W - 1, gx1); i++) {
        const [wx, wy] = grid.toWorld(i, j);
        if ((wx - x) ** 2 + (wy - y) ** 2 > r2) continue;
        const st = grid.stateAt(grid.idx(i, j));
        if (st === OCC) occCells++;
        else if (st === FREE) freeCells++;
        else unkCells++;
      }
    }
  }

  const latencyMs = performance.now() - t0;
  const byClass = Object.fromEntries(CLASSES.map((c, idx) => [c, counts[idx]]));
  return {
    ok: true,
    center: { x: +x.toFixed(2), y: +y.toFixed(2) },
    radius,
    totalPts,
    byClass,
    zRange: totalPts ? [Number(minZ.toFixed(2)), Number(maxZ.toFixed(2))] : null,
    nearestWallOrObjM: Number.isFinite(nearestObjDist) ? +nearestObjDist.toFixed(2) : null,
    grid: { freeCells, occCells, unkCells },
    latencyMs,
    text: [
      `Spatial Query (${x.toFixed(1)}, ${y.toFixed(1)}) r=${radius}m (${latencyMs.toFixed(1)} ms)`,
      `${totalPts} pts · floor ${counts[0]} · ceil ${counts[1]} · wall ${counts[2]} · obj ${counts[3]}`,
      `nearest wall/obj: ${Number.isFinite(nearestObjDist) ? nearestObjDist.toFixed(2) + ' m' : 'none'}`,
      `grid cells: ${freeCells} free · ${occCells} occ · ${unkCells} unknown`,
    ].join('\n'),
  };
}
