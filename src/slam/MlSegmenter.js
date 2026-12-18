// ML-based semantic segmentation of a 3D LiDAR map using a trained PyTorch VoxelSegNet-MLP
// exported to JSON weights (src/slam/mlSegModel.json) and ONNX (gazebo/.../models/seg_model.onnx).
// Returns per-point labels + hardware/compute metrics (inference latency, throughput, model size).
import model from './mlSegModel.json' with { type: 'json' };
import { extractVoxelFeatures, NUM_FEATURES } from './segFeatures.js';

export const CLASSES = model.classes;
export const MODEL_INFO = {
  name: model.name,
  architecture: model.architecture,
  params: model.params,
  classes: model.classes,
  eval: model.eval,
};

const MEAN = Float32Array.from(model.mean);
const STD = Float32Array.from(model.std);
const LAYERS = model.layers.map((l) => {
  if (l.type === 'linear') {
    const outDim = l.b.length, inDim = l.w[0].length;
    const w = new Float32Array(outDim * inDim);
    for (let o = 0; o < outDim; o++) for (let i = 0; i < inDim; i++) w[o * inDim + i] = l.w[o][i];
    return { type: 'linear', inDim, outDim, w, b: Float32Array.from(l.b) };
  }
  if (l.type === 'layernorm') {
    return { type: 'layernorm', dim: l.g.length, g: Float32Array.from(l.g), b: Float32Array.from(l.b) };
  }
  return { type: 'relu' };
});

function forwardOne(input, bufA, bufB) {
  let src = input, dst = bufA;
  let dim = NUM_FEATURES;
  for (const l of LAYERS) {
    if (l.type === 'linear') {
      const { inDim, outDim, w, b } = l;
      for (let o = 0; o < outDim; o++) {
        let sum = b[o];
        const row = o * inDim;
        for (let i = 0; i < inDim; i++) sum += w[row + i] * src[i];
        dst[o] = sum;
      }
      dim = outDim;
      src = dst;
      dst = src === bufA ? bufB : bufA;
    } else if (l.type === 'layernorm') {
      let mean = 0;
      for (let i = 0; i < dim; i++) mean += src[i];
      mean /= dim;
      let v = 0;
      for (let i = 0; i < dim; i++) { const d = src[i] - mean; v += d * d; }
      const inv = 1 / Math.sqrt(v / dim + 1e-5);
      for (let i = 0; i < dim; i++) src[i] = ((src[i] - mean) * inv) * l.g[i] + l.b[i];
    } else if (l.type === 'relu') {
      for (let i = 0; i < dim; i++) if (src[i] < 0) src[i] = 0;
    }
  }
  let best = 0;
  for (let c = 1; c < dim; c++) if (src[c] > src[best]) best = c;
  return best;
}

/**
 * Segment a 3D point cloud using the trained VoxelSegNet-MLP.
 * Returns { labels, voxels, validVoxels, metrics }.
 */
export function segmentPointsML(pts, { viewpoints = null, minNeighbours = 6, minObjectVoxels = 6 } = {}) {
  const t0 = performance.now();
  const n = pts.length / 3;
  const { list, vox, vidx, features, valid, keyOf } = extractVoxelFeatures(pts, { viewpoints, minNeighbours });

  const tInfer0 = performance.now();
  const xNorm = new Float32Array(NUM_FEATURES);
  const bufA = new Float32Array(64);
  const bufB = new Float32Array(64);
  let validVoxels = 0;

  for (let id = 0; id < list.length; id++) {
    const v = list[id];
    if (!valid[id]) { v.cls = 2; continue; }
    validVoxels++;
    const base = id * NUM_FEATURES;
    for (let f = 0; f < NUM_FEATURES; f++) xNorm[f] = (features[base + f] - MEAN[f]) / STD[f];
    v.cls = forwardOne(xNorm, bufA, bufB);
  }
  const inferMs = performance.now() - tInfer0;

  // Connected-component speckle removal for object voxels
  const seen = new Uint8Array(list.length);
  for (const start of list) {
    if (start.cls !== 3 || seen[start.id]) continue;
    const comp = [start];
    seen[start.id] = 1;
    for (let q = 0; q < comp.length; q++) {
      const u = comp[q];
      for (let a = -1; a <= 1; a++) {
        for (let b = -1; b <= 1; b++) {
          for (let c = -1; c <= 1; c++) {
            const w = vox.get(keyOf(u.i + a, u.j + b, u.k + c));
            if (w && w.cls === 3 && !seen[w.id]) { seen[w.id] = 1; comp.push(w); }
          }
        }
      }
    }
    if (comp.length < minObjectVoxels) for (const u of comp) u.cls = 2;
  }

  const labels = new Uint8Array(n);
  for (let p = 0; p < n; p++) labels[p] = list[vidx[p]].cls;
  const totalMs = performance.now() - t0;

  return {
    labels,
    voxels: list.length,
    validVoxels,
    metrics: {
      modelName: model.name,
      params: model.params,
      inferMs,
      totalMs,
      voxelsPerSec: inferMs > 0 ? Math.round((validVoxels / inferMs) * 1000) : 0,
      pointsPerSec: totalMs > 0 ? Math.round((n / totalMs) * 1000) : 0,
      throughputHz: totalMs > 0 ? +(1000 / totalMs).toFixed(1) : 0,
    },
  };
}
