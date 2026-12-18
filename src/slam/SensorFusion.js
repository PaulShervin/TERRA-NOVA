// Late-fusion projection between 3D LiDAR map points and the robot's front RGB camera (camera_link).
// Separates 360-deg LiDAR points into Camera+LiDAR fused vs LiDAR-only, and enriches front-FOV
// ML 'object' points with fine-grained asset labels from the camera modality.
import { SENSOR_FRAMES, ROBOT_SCALE } from '../Robot.js';

const CAM_OFFSET = SENSOR_FRAMES.camera_link.map((v) => v * ROBOT_SCALE);
const VFOV_HALF = (78 * Math.PI / 180) / 2;
const HFOV_HALF = Math.atan(Math.tan(VFOV_HALF) * 1.6); // 1.6 aspect ratio in Insets.js

export function fuseLidarAndCamera(hitStore, pose, { labels = null, maxRange = 20 } = {}) {
  const n = hitStore?.x?.length ?? 0;
  if (!n || !pose) return { ok: false, text: 'No mapped points or robot pose yet.' };

  const t0 = performance.now();
  const yaw = pose.yaw ?? 0;
  const c = Math.cos(yaw), s = Math.sin(yaw);
  const cx = (pose.x ?? 0) + c * CAM_OFFSET[0] - s * CAM_OFFSET[1];
  const cy = (pose.y ?? 0) + s * CAM_OFFSET[0] + c * CAM_OFFSET[1];
  const cz = (pose.z ?? 0) + CAM_OFFSET[2];

  let inCam = 0, lidarOnly = 0, fusedObjects = 0;
  const assets = new Map();

  for (let i = 0; i < n; i++) {
    const dx = hitStore.x[i] - cx, dy = hitStore.y[i] - cy, dz = hitStore.z[i] - cz;
    // Transform world delta into camera_link frame (+X forward, +Y left, +Z up)
    const fx = c * dx + s * dy;
    const ly = -s * dx + c * dy;
    if (fx < 0.2 || fx > maxRange) { lidarOnly++; continue; }
    const az = Math.abs(Math.atan2(ly, fx));
    const el = Math.abs(Math.atan2(dz, fx));
    if (az <= HFOV_HALF && el <= VFOV_HALF) {
      inCam++;
      const cls = labels && i < labels.length ? labels[i] : hitStore.cat[i];
      if (cls === 3) {
        fusedObjects++;
        const raw = hitStore.rawCat?.[i] ?? 'object';
        assets.set(raw, (assets.get(raw) ?? 0) + 1);
      }
    } else {
      lidarOnly++;
    }
  }

  const topAssets = [...assets.entries()].sort((a, b) => b[1] - a[1]).slice(0, 6);
  const latencyMs = performance.now() - t0;
  return {
    ok: true,
    inCam,
    lidarOnly,
    fusedObjects,
    assets: Object.fromEntries(topAssets),
    latencyMs,
    text: [
      `LiDAR + RGB Late Fusion (${latencyMs.toFixed(1)} ms)`,
      `camera FOV (78°): ${inCam} pts · LiDAR-only (360°): ${lidarOnly} pts`,
      `fused object pts: ${fusedObjects}`,
      topAssets.length ? `assets: ${topAssets.map(([k, v]) => `${k}(${v})`).join(', ')}` : 'assets: none in front FOV',
    ].join('\n'),
  };
}
