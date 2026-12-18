# System Architecture (HLD / LLD) & Quantitative Benchmark Report

**Project:** Terra Nova Sim — GPS-Denied Multi-Sensor 3D Mapping, Active Exploration & Label-Free Semantic Segmentation  
**Target Platforms:** Browser Digital Twin (Three.js / WebGL2) & Edge Robotics Stack (ROS 2 Jazzy / Gazebo Harmonic `mining_sim_gz`)

---

## Part 1: High-Level Design (HLD)

### 1.1 System Overview & Design Principles
Terra Nova Sim is an end-to-end autonomy and Digital Twin platform designed for GPS-denied, unstructured, and dynamic environments (subterranean mines, industrial plants, high-bay warehouses). The architecture enforces three core engineering principles:
1. **Single Source of Truth:** Both the Three.js visual scene and the analytical LiDAR ray-caster / Gazebo SDF exporter build from the same layout JSON or signed-distance field (`CaveField.js`), preventing geometry drift.
2. **Two-Layer Dynamic Safety:** Real-time collision avoidance (`Safety.js`, 3 s TTC) is decoupled from static map integration (`0.3 m/s` velocity filter), preventing moving traffic from smearing "ghost walls" while reacting immediately to hazards.
3. **Cross-Platform Parity:** Algorithms in `src/` (JavaScript) mirror the ROS 2 Python nodes in `gazebo/ros2_ws/src/mining_sim_gz/`, sharing identical coordinate conventions (ROS REP-103: `+X` forward, `+Y` left, `+Z` up) and the exported `seg_model.onnx` neural weights.

### 1.2 High-Level Architecture Diagram

```mermaid
flowchart LR
  subgraph Sensors["1. Multi-Sensor Payload (5 Hz)"]
    L["3D LiDAR (16x240 rays, 25 m, 2 cm noise)"]
    C["Front RGB Camera (78 deg VFOV, camera_link)"]
  end

  subgraph SafetyLayer["2. Dynamic Obstacle Layer"]
    S["Safety Tracker & 3 s TTC Predictor"]
    F["Velocity Filter (> 0.3 m/s excluded)"]
  end

  subgraph MappingSlam["3. Mapping & Localization"]
    OG["2D Occupancy Grid (0.2 m log-odds)"]
    MC["3D MapCloud (0.12 m) & hitStore (0.25 m)"]
    SM["Shadow SLAM (2D ICP + SE(2) Pose Graph)"]
  end

  subgraph Autonomy["4. Active Autonomy"]
    EX["Frontier Explorer (Yamauchi)"]
    PL["Dijkstra Planner + String-Pulling"]
    CTL["Diff-Drive Controller (20 ms substeps)"]
  end

  subgraph TwinML["5. ML & Digital Twin Analytics"]
    ML["VoxelSegNet-MLP (12->64->64->32->4, ONNX)"]
    SF["LiDAR + RGB Late Fusion"]
    CD["3D Change Detector (0.35 m voxels)"]
    SQ["Spatial Query Engine"]
  end

  L --> S --> F
  F --> OG --> EX --> PL --> CTL
  F --> MC --> ML
  L --> SM
  C --> SF
  ML --> SF
  MC --> CD
  MC --> SQ
  OG --> SQ
  S -->|"scale: 1.0 / 0.35 / 0.0"| CTL
```

---

## Part 2: Low-Level Design (LLD)

### 2.1 Coordinate Frames & Sensor Extrinsics
All internal robotics math uses **ROS REP-103** (`+X` forward, `+Y` left, `+Z` up). Conversion to Three.js (`+Y` up) is isolated in `src/core/coords.js` (`three = (x, z, -y)`).

| Frame | Offset from `base_link` (unscaled m) | Scaled (`ROBOT_SCALE = 1.35`) | Role |
|---|---|---|---|
| `base_link` | `(0, 0, 0)` | `(0, 0, 0)` | Differential-drive kinematic center |
| `lidar_link` | `(0, 0, 0.72)` | `(0, 0, 0.972)` | 16-beam 3D LiDAR origin |
| `camera_link` | `(0.33, 0, 0.38)` | `(0.446, 0, 0.513)` | Front RGB camera (`78°` VFOV, `1.6` aspect) |

### 2.2 Module-by-Module Specification

| Module | File(s) | Inputs | Outputs | Key Parameters / Thresholds |
|---|---|---|---|---|
| **LiDAR Raycaster** | `src/sensing/Lidar.js`, `Colliders.js`, `CaveLidar.js` | Robot pose, collider AABBs/cylinders or SDF | `3,840` rays/sweep `[x,y,z,cat,id]` | Elevation `-15°..+15°` (`2°` step), Azimuth `1.5°` step, $\sigma = 0.02\text{ m}$ |
| **Dynamic Safety** | `src/safety/Safety.js` | Raw LiDAR hits, robot pose, mover states | Speed scale `{1.0, 0.35, 0.0}`, filtered static hits | Mover threshold `0.3 m/s`, `confirmAge = 1.0 s`, `TTC_slow = 3.0 s`, `TTC_stop = 1.2 s` |
| **Occupancy Grid** | `src/mapping/OccupancyGrid.js` | Filtered rays, sensor origin | `W x H` log-odds grid (`UNKNOWN/FREE/OCC`) | `res = 0.2 m`, `L_occ = +1.0`, `L_free = -0.25`, clamped `[-2, +5]`, obstacle band `0.1–1.5 m` |
| **Explorer & Planner** | `src/mapping/Explorer.js`, `Planner.js` | `OccupancyGrid`, current pose | Smoothed waypoint path | 8-connected frontiers, `J = cost - 0.12*min(size,40)`, inflation `0.5→0.4→0.3 m` |
| **Shadow SLAM** | `src/slam/ScanMatcher.js`, `PoseGraph.js`, `SlamEstimator.js` | Noisy odom + non-floor 2D scan points | Corrected SE(2) pose, ATE/RPE, loop closures | Keyframes every `1.5 m / 0.4 rad`; loop closure `>= 30 m` path, `< 7 m` est, `<= 5 m` jump |
| **Feature Extractor** | `src/slam/segFeatures.js` | `hitStore` points, robot `trajectory` | `N_vox x 12` feature matrix | `VOXEL = 0.3 m`, `3x3x3` neighbourhood, `minNeighbours = 6`, Jacobi `3x3` PCA |
| **ML Segmenter** | `src/slam/MlSegmenter.js`, `mlSegModel.json`, `seg_model.onnx` | `12-D` normalized voxel features | Per-point class `{0..3}` + latency/Hz metrics | `12→64→64→32→4` (`LayerNorm+ReLU`), `7,524` params, `minObjectVoxels = 6` |
| **Digital Twin Tools** | `ChangeDetector.js`, `SpatialQuery.js`, `SensorFusion.js` | `hitStore`, baseline snapshot, `pose`, `OccupancyGrid` | Change clusters, radius class counts, fused FOV assets | Change voxel `0.35 m` (`3x3x3` noise tolerance), Query default `r = 6 m` |
| **ROS 2 Package** | `gazebo/ros2_ws/src/mining_sim_gz/` | `/lidar/points`, `/odom`, `/imu` | `/cmd_vel`, `/slam/pose`, `/semantic/points` | `segmentation_node.py` runs `seg_model.onnx` via `onnxruntime` |

### 2.3 Control Loop Sequence (`0.2 s` / `5 Hz` Cycle)

```mermaid
sequenceDiagram
  participant L as Lidar (5 Hz)
  participant S as Safety.js
  participant M as OccupancyGrid & MapCloud
  participant E as Explorer & Planner
  participant C as RobotController (50 Hz)

  L->>S: 3,840 ray hits + dynamic lookup
  S->>C: speedScale (1.0 / 0.35 / 0.0)
  S->>M: static-only hits (movers > 0.3 m/s filtered)
  M->>E: updated grid + frontiers
  E->>C: smoothed Dijkstra waypoints (every 1.5 s)
  C->>L: new robot pose (20 ms substeps)
```

---

## Part 3: Quantitative Benchmark Matrix & Algorithm Selection

### 3.1 Segmentation Algorithm Selection Matrix

| Algorithm | Accuracy (Warehouse) | Accuracy (Industrial) | Accuracy (Cave) | Inference Latency (CPU) | Model Size | Edge & Browser Fit | Selection Decision |
|---|---|---|---|---|---|---|---|
| **Geometric PCA Heuristic** (`Segmenter.js`) | 65.0% | — | 79.9% (`62.0%` mIoU) | ~10–15 ms / map | 0 KB | High | **Baseline** (fails on cluttered racks) |
| **`VoxelSegNet-MLP`** *(Ours, 12-D PCA + MLP)* | **83.8%** (`69.0%` mIoU) | **86.5%** (`74.7%` mIoU) | **82.0%** (`62.8%` mIoU) | **0.6 µs/voxel** (`89.5 ms / 145k vox`) | **31.2 KB ONNX** (`7.5k` params) | **Optimal** (runs in JS & ROS 2 CPU) | **Selected** |
| **Sparse 3D Conv** (`MinkUNet` / `RandLA-Net`) | High (SOTA) | High | High | ~100–400 ms (needs CUDA) | 5–50 MB | Poor for browser / CPU-only edge | Rejected (GPU dependency) |
| **2D RGB** (`YOLO-Seg` / `SegFormer`) | High in lit FOV | High in lit FOV | **Fails in 0-lux cave** | ~100–300 ms (WASM) | 6–25 MB | Narrow FOV (~78°), blind in dark | Deferred to MVP Late Fusion |

### 3.2 Exploration, SLAM & Dynamic Safety Benchmarks
Measured via `scripts/evaluate.mjs` (Cave, 3 seeds, 1,200 s cap) and `scripts/evaluate-warehouse.mjs` (Warehouse, 3 seeds, 600 s cap):

| Metric | Cave (`balanced`) | Warehouse (`full`) | Warehouse (`safety OFF`) | Warehouse (`filter OFF`) | Target |
|---|---|---|---|---|---|
| **Map Coverage (%)** | **92.7%** | **94.3%** | 94.3% | 94.3% | $\ge 90\%$ |
| **Completion Time (s)** | 584 s | **425 ± 69 s** | 408 ± 72 s | 570 ± 26 s | Minimize |
| **SLAM ATE (m)** | **1.42 m** *(vs 6.80 m odom)* | — | — | — | $> 75\%$ drift cut |
| **Mover Contacts / Run** | N/A | **0.3 ± 0.6** (`0.1 s`) | 5.0 ± 1.7 (`7.8 s`) | 0.0 (`0.0 s`) | $> 90\%$ cut |
| **Ghost Map Cells (adj)** | N/A | **45** | 15 | 111 | Minimize |

---

## Part 4: Dataset Details & Runtime Compute / Power Profiling

### 4.1 Synthetic LiDAR Voxel Dataset (`scripts/export-seg-dataset.mjs`)
- **Labeling Method:** 100% automatic from simulator ray-hit object categories (zero manual labeling).
- **Leakage Prevention:** Strict environment-seed separation (**Seed 1** = Train, **Seed 2** = Held-out Test with independent LiDAR noise RNG and `+30 s` shifted warehouse fleet phase).
- **Split Sizes:**
  - **Train (`Seed 1`):** `151,740` voxels (`cave`: `32,044`, `industrial`: `64,168`, `warehouse`: `55,528`)
  - **Test (`Seed 2`):** `145,561` voxels (`cave`: `27,690`, `industrial`: `62,288`, `warehouse`: `55,583`)
- **Train Class Distribution:** `floor`: `55,751` (36.7%), `wall`: `49,076` (32.3%), `object`: `28,025` (18.5%), `ceiling`: `18,888` (12.4%).

### 4.2 Runtime Compute & Power Profiling

| Workload / Target | Hardware Profile | Measured / Estimated Latency | Memory / Footprint | Frame Budget (`5 Hz = 200 ms`) |
|---|---|---|---|---|
| **Browser LiDAR + Mapping + Planner** | Workstation CPU (JS) | `~12 ms` / sweep (raycast + grid) | `< 150 MB` GPU/RAM (`MapCloud`) | **6% of budget** |
| **`VoxelSegNet-MLP` (Browser JS)** | Workstation CPU (JS) | `~5–20 ms` (on-demand map) | `160 KB` JSON weights | On-demand / 0.3–1 Hz |
| **`VoxelSegNet-MLP` (ONNX CPU)** | x86 / ARM CPU (`onnxruntime`) | **89.46 ms / 145,561 voxels** (`0.6 µs/vox`) | **31.2 KB** ONNX file | **< 2% of budget** per sweep (`~1k` vox) |
| **Edge Robot Deployment (Estimated)** | NVIDIA Jetson Orin Nano (`15 W` TDP) | `< 25 ms` total (SLAM + ONNX + Nav2) | `< 1.2 GB` RAM total | **~12.5% of 200 ms budget** |
