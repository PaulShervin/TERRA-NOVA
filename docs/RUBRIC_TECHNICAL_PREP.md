# Terra Nova Sim — Fast-Study Rubric & Deliverable Guide

> **30-Second Cheat Sheet (Memorize These 5 Numbers):**
> - **Exploration Coverage:** `92.7%` (Cave) & `94.3%` (Warehouse) via **active frontier exploration** (not pre-set paths)
> - **SLAM Error (ATE):** `1.42 m` vs `6.80 m` odometry-only (**79% drift reduction**)
> - **Dynamic Safety:** `0.3` contacts/run vs `5.0` without safety (**94% fewer collisions**)
> - **Label-Free ML Segmentation:** `83.8%` Warehouse (up from `65.0%`), `86.5%` Industrial, `82.0%` Cave (**0 manual labels**)
> - **Edge Hardware Speed:** `7,524` params · `31.2 KB` ONNX · `0.6 µs/voxel` on CPU (fits 15 W Jetson Orin Nano)

---

## 1. Challenge Statement & Background (8 pts)
- **Who is the user?** Industrial, mining, construction, and infrastructure survey/robotics teams (e.g., L&T) inspecting **GPS-denied, unstructured, dynamic, or hazardous sites** (subterranean mines, complex steel plants, warehouses).
- **What is the problem?** Manual field surveys expose humans to severe safety risks and produce raw, unlabeled point clouds/2D images that require expensive manual segmentation before becoming a usable Digital Twin.
- **Core Requirement:** Process **multi-sensor feeds (3D LiDAR + RGB camera)** in GPS-denied environments to reconstruct dense 3D maps and **automatically classify geometric features & physical assets** (`pillars`, `equipment`, `pathways`, `fences`, `humans`, `racks`, `vehicles`) **without manual labeling**, across **any terrain and lighting**.
- **Bonus Capabilities Covered:**
  1. **Full Platform Autonomy:** *(a)* **Active frontier exploration** (`Explorer.js` — robot decides where to go next, not following a fixed path) + *(b)* **Real-time obstacle avoidance** (`Safety.js` 3 s TTC prediction + slow/stop).
  2. **Dynamic Digital Twin Dashboard:** *(a)* Asset identification, *(b)* Change detection (live log-odds map updates + static promotion of parked movers), *(c)* Asset/fleet condition & KPI monitoring (`KpiPanel.js`), *(d)* Spatial querying (occupancy grid queries, zone anchors, terrain height `floorAt`, JSON export).

---

## 2. Proposed Solution (13 pts)
- **Multi-Sensor Pipeline:**
  - **16-beam 3D LiDAR (`5 Hz`, `25 m`, `3,840` rays/sweep):** Primary 3D geometry & SLAM sensor (works in **0-lux dark caves** and sloped terrain).
  - **Front RGB Camera (`camera_link`):** Live visual feed in the Digital Twin HUD + ready for RGB-LiDAR fusion via calibrated `SENSOR_FRAMES` (`Robot.js`).
- **Label-Free Automatic Classification (Zero Manual Labeling):**
  - **Geometric Baseline (`Segmenter.js`):** PCA surface normals + viewpoint convexity (`floor`, `ceiling`, `wall`, `object`).
  - **Trained ML Upgrade (`VoxelSegNet-MLP`, `MlSegmenter.js`):** 4-layer PyTorch MLP (`12 → 64 → 64 → 32 → 4`, `7,524` params) trained on **auto-generated simulator labels** (zero human annotation) using 12 local geometry features (`segFeatures.js`).
- **Why it beats existing approaches:**
  - *Vs. Manual Survey / Labeling:* Zero human entry into hazardous zones; automatic per-voxel classification in real time.
  - *Vs. Geometric Thresholds alone:* **+18.8% higher accuracy** in cluttered warehouses (**83.8% vs. 65.0%**).
  - *Vs. Heavy 3D AI (`MinkUNet` / `RandLA-Net`):* **31.2 KB ONNX**, **0.6 µs/voxel** on CPU — no heavy GPU required.
  - *Vs. Camera-only (`YOLO` / `RGB-SLAM`):* Works in **any lighting** (pitch-dark mines) and **$360^\circ$**.

---

## 3. SWOT Analysis (5 pts)
- **Strength:** Hardware-agnostic ROS 2 package (`mining_sim_gz`) + browser Digital Twin + **31.2 KB ONNX** model with **44/44** passing unit tests.
- **Weakness:** Web controller drives on ground-truth pose (SLAM runs in shadow mode); rotating forklifts still cause rare contacts (`0.3/run`).
- **Opportunity:** Extend the Digital Twin dashboard with **cloud sync**, multi-visit **3D structural diffing**, and **fine-grained asset classes** (`pillar`, `machinery`, `human`, `forklift`) via RGB + LiDAR fusion.
- **Threat:** Sim-to-real gap (real LiDAR motion distortion, mine dust, and wheel slip on loose gravel).
- **Risk Mitigation:** ROS 2 package already supports `pose_source:=slam` to close the loop on SLAM, log-odds + 26-connected clustering reject dust speckle, and normalized local PCA features generalize across terrains.

---

## 4. Implementation & Deliverables Mapping (15 pts)
- **1. System Architecture (HLD & LLD):** Documented in [ALGORITHMS.md](file:///c:/TERRA-NOVA/ALGORITHMS.md), [SUBMISSION.md](file:///c:/TERRA-NOVA/docs/SUBMISSION.md), and [ML_SEGMENTATION.md](file:///c:/TERRA-NOVA/docs/ML_SEGMENTATION.md).
  - *Flow:* `Lidar` (5 Hz) → `Safety` (3 s TTC + `0.3 m/s` mover filter) → `OccupancyGrid` (0.2 m) & `MapCloud` (0.12 m) → `Explorer` (Yamauchi frontiers) + `Planner` (Dijkstra) → `RobotController` + `MlSegmenter`.
- **2. Quantitative Benchmark Matrix & Compute Profiling:**
  - Exploration, SLAM drift (ATE/RPE), safety contacts, segmentation accuracy/mIoU, and ONNX CPU latency (`data/eval/*`, `docs/ML_SEGMENTATION.md`).
- **3. Engineering Report & Plug-and-Play Robot Package:**
  - Hardware-agnostic ROS 2 Jazzy / Gazebo Harmonic package (`gazebo/ros2_ws/src/mining_sim_gz`) using standard ROS topics (`/lidar/points`, `/odom`, `/cmd_vel`) + `seg_model.onnx`.
- **4. 3D Visualization Viewer & Automatic Asset Labeling:**
  - Interactive Three.js Digital Twin (`?env=industrial|cave|warehouse`) with RGB inset, live 3D LiDAR cloud, 2D occupancy map, semantic view, bounding-box/category annotations (`DebugLayer.js`), and live ML segmentation metrics.

---

## 5. Testing and Analysis (15 pts)
- **Test Setup:** `44/44` unit tests (`npm test`), multi-seed headless benchmarks (`evaluate.mjs`, `evaluate-warehouse.mjs`), and strict seed-split ML evaluation (Seed 1 train `151,740` voxels vs. Seed 2 test `145,561` voxels).
- **Measured Results vs. Targets:**
  - **Active Exploration Coverage:** `92.7%` (Cave) & `94.3%` (Warehouse) — *exceeds 90% target.*
  - **SLAM Drift (ATE):** `1.42 m` vs `6.80 m` odom-only (**79% reduction**) — *exceeds 75% target.*
  - **Obstacle Avoidance:** `0.3` contacts/run vs `5.0` without safety (**94% reduction**) — *exceeds 90% target.*
  - **ML Segmentation:** `86.5%` (Industrial), `83.8%` (Warehouse), `82.0%` (Cave); ONNX CPU latency `89.5 ms` for `145k` voxels (**0.6 µs/voxel**).
- **Limitations:** Warehouse ceiling IoU is `0.0%` (above $\pm 15^\circ$ LiDAR FOV); cave object IoU is `13.7%` (boulders blend smoothly with SDF walls); constant-velocity TTC misses in-place forklift rotation.

---

## 6. POC Demonstration (20 pts)
- **Input → Output:** Live 3D LiDAR + RGB camera feeds → 3D point cloud, 2D occupancy map, autonomous frontier pathing, dynamic TTC avoidance, and ML segmented classes.
- **Demo Steps:**
  1. `http://localhost:5173/?env=warehouse` → show **active frontier exploration** (no fixed path), live **RGB Camera + LiDAR + Occupancy insets**, and **3 s TTC avoidance** around moving forklifts/workers.
  2. Open **Controls → ML Segmentation & Hardware** → click **Segment current map** (`ML Neural Net` vs `Geometric PCA`) to show live Accuracy, mIoU, `ms`, and `Hz`.
  3. Open **KPI dashboard** (asset/fleet monitoring) & **Debug layer** (bounding boxes + asset labels).
  4. Switch to `?env=cave` → show **0-lux subterranean terrain**, SLAM loop closures (gold), and 3D segmented cave map.
- **Repeatability:** `npm run dev` (live UI), `npm test && npm run build` (44 tests + bundle), `python -u scripts/train_seg_model.py` (retrain + ONNX export).

---

## 7. POC to MVP Plan (7 pts)
- **Gaps:** (1) Close control loop on SLAM in web UI (already supported via `pose_source:=slam` in ROS 2); (2) Replace ray-cast mover boxes with DBSCAN + Kalman 3D clustering; (3) Add cloud sync (WebSocket/MQTT) & multi-visit 3D structural diffing to the Digital Twin dashboard.
- **MVP Milestones (8 weeks):**
  - **M1 (W1–2):** Closed-loop `pose_source:=slam` + `seg_model.onnx` in Gazebo (`mining_sim_gz`).
  - **M2 (W3–4):** Raw-point 3D clustering + Kalman tracker + RGB-LiDAR fusion for fine-grained asset classes (`human`, `forklift`, `pillar`, `equipment`).
  - **M3 (W5–6):** Cloud-synced Digital Twin backend (multi-visit structural change diffing + spatial SQL/octree queries) + Jetson Orin Nano deployment.
  - **M4 (W7–8):** Field validation on physical 16-beam LiDAR AMR ($>90\%$ coverage, $5\text{–}10\text{ Hz}$ real-time).

---

## 8. POC & MVP Costs (5 pts)
- **POC Cost:** **\$0** (open-source Three.js, PyTorch CPU, ONNX, ROS 2 Jazzy / Gazebo).
- **MVP Hardware Estimate (~$\$2{,}800\text{–}\$3{,}500$ / unit):** 16-beam LiDAR ($\$1{,}500\text{–}\$2{,}000$) + Jetson Orin Nano 8GB ($\$500$) + mobile base/IMU/encoders/RGB camera ($\$800\text{–}\$1{,}000$).
- **Main Assumption:** Software is tuned for a **16-beam LiDAR** rather than an expensive 64/128-beam unit.

---

## 9. Results & Conclusion (7 pts)
- **What Results Establish:** Proves label-free ML segmentation (`83.8–86.5%` acc, `0.6 µs/voxel`), active frontier exploration (`92.7–94.3%` coverage), SLAM (`79%` drift cut), and dynamic safety (`94%` contact cut) work together in real time on edge-sized compute.
- **Practical Benefit:** Eliminates hazardous manual surveys and manual point-cloud labeling in mines, plants, and warehouses.
- **Main Limitation:** Needs physical hardware-in-the-loop validation for real LiDAR motion distortion and cloud-synced multi-session change detection.
