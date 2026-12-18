// Shared 0.3 m voxelization + 12-D geometric feature extraction for ML segmentation.
// Used identically during dataset export (training) and live browser/Node inference (zero train-serve skew).

export const VOXEL_SIZE = 0.3;
export const NUM_FEATURES = 12;
const VP_CELL = 4;

const keyOf = (i, j, k) => ((i + 512) * 1024 + (j + 512)) * 1024 + (k + 512);

/** Eigen-decomposition of a symmetric 3x3 (Jacobi). Returns eigenvalues (descending) and smallest-eigenvalue normal. */
function eig3(a) {
  const A = [a[0], a[1], a[2], a[1], a[3], a[4], a[2], a[4], a[5]];
  const V = [1, 0, 0, 0, 1, 0, 0, 0, 1];
  for (let sweep = 0; sweep < 12; sweep++) {
    if (Math.abs(A[1]) + Math.abs(A[2]) + Math.abs(A[5]) < 1e-12) break;
    for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
      const apq = A[3 * p + q];
      if (Math.abs(apq) < 1e-14) continue;
      const th = (A[3 * q + q] - A[3 * p + p]) / (2 * apq);
      const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1));
      const c = 1 / Math.sqrt(t * t + 1);
      const s = t * c;
      for (let k = 0; k < 3; k++) {
        const akp = A[3 * k + p], akq = A[3 * k + q];
        A[3 * k + p] = c * akp - s * akq; A[3 * k + q] = s * akp + c * akq;
      }
      for (let k = 0; k < 3; k++) {
        const apk = A[3 * p + k], aqk = A[3 * q + k];
        A[3 * p + k] = c * apk - s * aqk; A[3 * q + k] = s * apk + c * aqk;
      }
      for (let k = 0; k < 3; k++) {
        const vkp = V[3 * k + p], vkq = V[3 * k + q];
        V[3 * k + p] = c * vkp - s * vkq; V[3 * k + q] = s * vkp + c * vkq;
      }
    }
  }
  const ev = [A[0], A[4], A[8]];
  const order = [0, 1, 2].sort((x, y) => ev[y] - ev[x]);
  const m = order[2];
  return { l: order.map((i) => Math.max(ev[i], 0)), n: [V[m], V[3 + m], V[6 + m]] };
}

function buildViewpointHash(vp) {
  const cells = new Map();
  for (let i = 0; i < vp.length; i += 3) {
    const k = Math.floor(vp[i] / VP_CELL) * 65536 + Math.floor(vp[i + 1] / VP_CELL);
    const l = cells.get(k);
    if (l) l.push(i); else cells.set(k, [i]);
  }
  return { vp, cells };
}

function nearestViewpoint(h, x, y, z) {
  const cx = Math.floor(x / VP_CELL), cy = Math.floor(y / VP_CELL);
  let best = null, bd = Infinity;
  for (let a = -1; a <= 1; a++) {
    for (let b = -1; b <= 1; b++) {
      const l = h.cells.get((cx + a) * 65536 + (cy + b));
      if (!l) continue;
      for (const i of l) {
        const d = (h.vp[i] - x) ** 2 + (h.vp[i + 1] - y) ** 2 + (h.vp[i + 2] - z) ** 2;
        if (d < bd) { bd = d; best = i; }
      }
    }
  }
  return best === null
    ? [x, y, z + 1, 1]
    : [h.vp[best], h.vp[best + 1], h.vp[best + 2], Math.sqrt(bd)];
}

/**
 * Voxelize `pts` (interleaved Float32Array [x,y,z,...]) and compute 12-D features per voxel.
 * Returns { list, vox, vidx, features: Float32Array(nv * 12), valid: Uint8Array(nv) }.
 */
export function extractVoxelFeatures(pts, { viewpoints = null, minNeighbours = 6 } = {}) {
  const n = pts.length / 3;
  const vox = new Map();
  const vp = viewpoints ? buildViewpointHash(viewpoints) : null;
  const vidx = new Int32Array(n);

  for (let p = 0; p < n; p++) {
    const x = pts[3 * p], y = pts[3 * p + 1], z = pts[3 * p + 2];
    const i = Math.floor(x / VOXEL_SIZE), j = Math.floor(y / VOXEL_SIZE), k = Math.floor(z / VOXEL_SIZE);
    const key = keyOf(i, j, k);
    let v = vox.get(key);
    if (!v) {
      v = { i, j, k, n: 0, sx: 0, sy: 0, sz: 0, cls: 2, id: vox.size };
      vox.set(key, v);
    }
    v.n++; v.sx += x; v.sy += y; v.sz += z;
    vidx[p] = v.id;
  }

  const list = [...vox.values()];
  const nv = list.length;
  const colMin = new Map();
  const colKey = (cx, cy) => Math.floor(cx / 1.5) * 65536 + Math.floor(cy / 1.5);

  for (const v of list) {
    v.cx = v.sx / v.n; v.cy = v.sy / v.n; v.cz = v.sz / v.n;
    const ck = colKey(v.cx, v.cy);
    const m = colMin.get(ck);
    if (m === undefined || v.cz < m) colMin.set(ck, v.cz);
  }

  const features = new Float32Array(nv * NUM_FEATURES);
  const valid = new Uint8Array(nv);

  for (const v of list) {
    let w = 0, mx = 0, my = 0, mz = 0;
    const nb = [];
    for (let a = -1; a <= 1; a++) {
      for (let b = -1; b <= 1; b++) {
        for (let c = -1; c <= 1; c++) {
          const u = vox.get(keyOf(v.i + a, v.j + b, v.k + c));
          if (!u) continue;
          nb.push(u); w += u.n; mx += u.cx * u.n; my += u.cy * u.n; mz += u.cz * u.n;
        }
      }
    }
    if (w < minNeighbours || nb.length < 4) continue;
    valid[v.id] = 1;
    mx /= w; my /= w; mz /= w;

    let xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
    for (const u of nb) {
      const dx = u.cx - mx, dy = u.cy - my, dz = u.cz - mz;
      xx += u.n * dx * dx; xy += u.n * dx * dy; xz += u.n * dx * dz;
      yy += u.n * dy * dy; yz += u.n * dy * dz; zz += u.n * dz * dz;
    }
    const { l, n: nrm } = eig3([xx / w, xy / w, xz / w, yy / w, yz / w, zz / w]);
    const s1 = Math.sqrt(l[0]), s2 = Math.sqrt(l[1]), s3 = Math.sqrt(l[2]);
    const lin = s1 > 1e-6 ? (s1 - s2) / s1 : 0;
    const pla = s1 > 1e-6 ? (s2 - s3) / s1 : 0;
    const sph = s1 > 1e-6 ? s3 / s1 : 0;

    let oz = Math.abs(nrm[2]), cvx = 0, dist = 5;
    if (vp) {
      const o = nearestViewpoint(vp, v.cx, v.cy, v.cz);
      const dot = nrm[0] * (o[0] - v.cx) + nrm[1] * (o[1] - v.cy) + nrm[2] * (o[2] - v.cz);
      const sgn = dot >= 0 ? 1 : -1;
      oz = sgn * nrm[2];
      dist = o[3];
      let cv = 0, cn = 0;
      for (const u of nb) {
        if (u === v) continue;
        cv += ((u.cx - v.cx) * nrm[0] + (u.cy - v.cy) * nrm[1] + (u.cz - v.cz) * nrm[2]) * sgn;
        cn++;
      }
      cvx = cn ? cv / cn : 0;
    }

    const nxy = Math.hypot(nrm[0], nrm[1]);
    const zRel = Math.min(10, Math.max(0, v.cz - colMin.get(colKey(v.cx, v.cy))));
    const base = v.id * NUM_FEATURES;
    features[base + 0] = oz;
    features[base + 1] = nxy;
    features[base + 2] = s1;
    features[base + 3] = s2;
    features[base + 4] = s3;
    features[base + 5] = lin;
    features[base + 6] = pla;
    features[base + 7] = sph;
    features[base + 8] = cvx;
    features[base + 9] = zRel;
    features[base + 10] = Math.log1p(v.n);
    features[base + 11] = Math.min(dist, 25) / 25;
  }

  return { list, vox, vidx, features, valid, keyOf };
}
