# L&T Judge Q&A Prep — Aligned to Challenge & Deliverables

> **Answering Formula (3 Beats):**
> 1. **Plain-English Conclusion** (1 sentence)
> 2. **Technical Mechanism** (exact module/algorithm)
> 3. **Measured Evidence** (exact numbers from our tests)

---

## 1. Core Challenge: Multi-Sensor, Label-Free & Any Terrain/Lighting

### Q1. "The challenge asks for multi-sensor (LiDAR + RGB) mapping in any terrain and lighting without manual labeling. How does your system handle all three?"
- **Simple Answer:** 3D LiDAR handles **any lighting** (even 0-lux caves) and **sloped terrain**, while our ML model trains on **auto-generated simulator labels** with **zero manual annotation**.
- **Technical Depth:**
  - *Lighting & Terrain:* `Lidar.js` / `CaveField.js` uses 16-beam 3D geometry ($3{,}840$ rays/sweep at $5\text{ Hz}$), and `CaveMapper.js` measures obstacle heights *relative to the local sloped floor* (`floorAt(x, y)`), not a flat $z=0$ plane. The front RGB camera (`camera_link`) streams live visual context in the Digital Twin and shares calibrated extrinsics (`SENSOR_FRAMES` in `Robot.js`) for future RGB-LiDAR fusion.
  - *Zero Manual Labeling:* `Segmenter.js` uses pure PCA geometry, and `VoxelSegNet-MLP` (`MlSegmenter.js`) learns from ray-cast ground truth exported automatically by `export-seg-dataset.mjs`.
- **Evidence:** Works across **3 distinct terrains** (flat warehouse, cluttered industrial plant, sloped 3D cave) with **82.0%–86.5%** ML accuracy and **0** manual labels.

### Q2. "Your ML model predicts 4 classes (`floor, ceiling, wall, object`), but the prompt mentions pillars, equipment, pathways, fences, and humans. How do you address that?"
- **Simple Answer:** Our live 3D viewer and Ray-Cast Digital Twin already track **all 21 fine-grained asset classes** (`pillar`, `machinery`, `pathway`, `fence`, `person`, `vehicle`, `rack`), and our label-free ML model proves the core 4-class geometry pipeline that scales directly to those classes.
- **Technical Depth:** `CATEGORY_COLORS` (`materials.js`) and `DebugLayer.js` render bounding boxes and labels for all 21 asset types. For label-free ML, we intentionally started with the 4 universal structural classes (`floor`, `ceiling`, `wall`, `object`) so **one 31.2 KB ONNX model** generalizes across caves, factories, and warehouses. In MVP, adding a second classification head or fusing `YOLO-Seg` on the RGB feed splits `object` into `human`, `forklift`, `pillar`, and `equipment`.

---

## 2. Bonus Capability 1: Full Platform Autonomy (Active Exploration + Avoidance)

### Q3. "How do we know your robot is doing true active exploration and not just following a pre-programmed path?"
- **Simple Answer:** We never give the robot a route—it discovers **frontiers** (boundaries between known free space and unknown space) on the fly and plans its own path using Dijkstra.
- **Technical Depth:** Every `1.5 s`, `Explorer.js` finds 8-connected frontier clusters on the `OccupancyGrid`, scores each cluster by $J = \text{pathCost} - 0.12 \min(\text{size}, 40) - 3 \cdot \mathbb{I}[\text{near prev goal}]$, blacklists stuck goals, plans with obstacle-inflated Dijkstra (`Planner.js`), and returns home automatically only when no reachable frontiers remain. *(We even have a separate `Patrol` mode in Controls so judges can directly compare fixed-path vs. active exploration!)*
- **Evidence:** Autonomously explores **92.7%** of the cave and **94.3%** of the warehouse from scratch.

### Q4. "How does real-time obstacle avoidance work with moving workers and forklifts?"
- **Simple Answer:** A **two-layer system**: a **3-second prediction brake** stops collisions, while a **velocity filter** keeps moving traffic from polluting the map with ghost walls.
- **Technical Depth:** `Safety.js` tracks dynamic agents, predicts their trajectory **3 s** ahead, slows to `35%` if $\text{TTC} < 3\text{ s}$, and stops (`0%`) if $\text{TTC} < 1.2\text{ s}$. Hits moving $> 0.3\text{ m/s}$ are excluded from the static `OccupancyGrid` until they park for $> 1\text{ s}$.
- **Evidence:** Cuts mover contacts by **94%** (**0.3 vs. 5.0** episodes/run; **0.1 s vs. 7.8 s** contact time) and speeds up exploration from **570 s to 425 s**.

---

## 3. Bonus Capability 2: Dynamic Digital Twin Dashboard

### Q5. "The prompt asks for a cloud-synced Digital Twin with asset ID, change detection, condition monitoring, and spatial querying. What is live today vs. MVP?"
- **Simple Answer:** **Asset ID, condition/KPI monitoring, and local spatial querying** are live in the browser Digital Twin today; **automated change detection** works live for moving/parked obstacles via log-odds updates, while **cloud sync + multi-visit 3D diffing** are our Phase-2 MVP extension.
- **Technical Depth (Be 100% transparent—L&T judges respect honesty):**
  - *Asset Identification (Live):* `MlSegmenter.js` + `DebugLayer.js` (bounding boxes, category labels) + `SemanticView.js`.
  - *Condition & Fleet Monitoring (Live):* `KpiPanel.js` + `kpiTracker.js` tracks live AMR/forklift utilization (`driving/handling/waiting %`), pallet/parcel/dock throughput, safety slow/stop events, and ML inference health (`ms`, `Hz`), with downloadable JSON reports.
  - *Change Detection (Partial Live):* `OccupancyGrid` log-odds (`+1.0 / -0.25`) + `Safety.js` static promotion (`> 1 s`) dynamically updates the map when objects appear or move; cross-session 3D point-cloud diffing is MVP.
  - *Spatial Querying (Live Local):* `OccupancyGrid` free/occupied queries, `CaveField.floorAt(x, y)` terrain queries, zone anchors, and full layout JSON export (`data/environment.json`); cloud WebSocket/MQTT sync is MVP.

---

## 4. Deliverables: Hardware-Agnostic Package, Profiling & Engineering Limits

### Q6. "Is your robot deployment package truly plug-and-play and hardware-agnostic?"
- **Simple Answer:** Yes—our ROS 2 Jazzy package (`mining_sim_gz`) uses **standard ROS 2 message interfaces** and a **31.2 KB ONNX model**, so it doesn't care which LiDAR brand or chassis you plug in.
- **Technical Depth:** `scan_slam_node`, `explorer_node`, and `segmentation_node` subscribe to standard `sensor_msgs/PointCloud2` (`/lidar/points`) and `nav_msgs/Odometry` (`/odom`) and publish `geometry_msgs/Twist` (`/cmd_vel`). Swapping a Hesai, Ouster, or Velodyne 16-beam LiDAR only changes the sensor driver launch file.

### Q7. "What about compute and power profiling for an edge robot?"
- **Simple Answer:** Our ML model uses only **7,524 parameters (31.2 KB ONNX)** and runs in **0.6 µs/voxel** on a CPU, easily fitting inside a **15 W Jetson Orin Nano** alongside SLAM and navigation.
- **Technical Depth:** On `145,561` test voxels, `onnxruntime` CPU took **89.46 ms** total. A single 5 Hz LiDAR sweep (`~3,840` points / `~800–1,500` voxels) takes **< 5 ms** for ML inference, leaving >95% of the `200 ms` frame budget for ICP SLAM (`ScanMatcher.js`) and Dijkstra planning.

### Q8. "What is the biggest technical limitation of your current POC?"
- **Simple Answer:** Two honest limits: the web controller uses ground-truth pose (SLAM runs in shadow mode), and rotating forklifts can still clip a stopped robot (`0.3` contacts/run).
- **Technical Depth:** We already built `pose_source:=slam` in the ROS 2 launch file to close the control loop on SLAM, and adding angular-velocity ($\omega$) swept-footprint inflation to `Safety.js` resolves rotating-forklift edge cases.
