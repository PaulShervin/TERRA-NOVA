# Submission brief – Label-Free Semantic 3D Mapping and Active Exploration in GPS-Denied Environments

## One-paragraph summary
A browser-based digital twin (Three.js) plus an exportable ROS 2 / Gazebo package in which a mobile robot with a simulated 16-beam 3D LiDAR
explores **three GPS-denied worlds without any pose from outside** (an industrial mining facility, an underground cave, and a
robotic distribution warehouse), builds a 3D point-cloud map and a 2D occupancy map, plans with frontier-based active exploration,
estimates its own motion with scan-matching + pose-graph SLAM, segments the map **without semantic labels** (geometry only), and in the
warehouse additionally copes with a live fleet of forklifts, AMRs and people using a two-layer dynamic-obstacle design.

## What is implemented (and where)
| Capability | Where | Evidence |
|---|---|---|
| 3 environments, one shared pipeline (layout JSON -> instanced models -> LiDAR colliders -> mapper) | `src/`, `src/cave/`, `src/warehouse/` | `?env=industrial`, `?env=cave`, `?env=warehouse` |
| Simulated 3D LiDAR (ray casting, noise) | `src/sensing/` | `tests/raycast.test.mjs` |
| Log-odds occupancy grid, 3D point-cloud map | `src/mapping/` | `tests/occupancy.test.mjs` |
| Frontier-based active exploration (Dijkstra, frontier clustering) | `src/mapping/Explorer.js`, `Planner.js` | 94 % coverage, all 3 worlds |
| Scan matching + pose-graph SLAM (shadow mode) | `src/slam/` | `data/eval/*` ATE / RPE |
| Label-free geometric segmentation | `src/slam/Segmenter.js` | accuracy / mIoU in `data/eval/` |
| Warehouse: 72x48x10.5 m, 16 rack rows, 10 docks, sorter, palletizer arms, cold room, mezzanine | `src/warehouse/layout/`, `models/` | `npm run validate:warehouse` |
| Live fleet: 5 AMRs, 3 forklifts, 7 workers, 6 trucks, parcels, 2 robot arms (IK) | `src/warehouse/fleet/` | demo tour, KPI panel |
| Dynamic-obstacle handling (map filter + 3 s prediction + slow/stop) | `src/safety/` | `tests/safety.test.mjs`, table below |
| Judge tools: guided demo tour, live KPI dashboard, downloadable run report | `src/warehouse/tour/`, `kpi/` | Controls -> Judge tools |
| Gazebo / ROS 2 export of industrial, cave, warehouse (+ animated actors) | `scripts/export-gazebo*.mjs`, `gazebo/` | SDF parses; **not run in Gazebo** |
| Automated checks (43 unit tests, layout validation, CI) | `tests/`, `.github/workflows/ci.yml` | `npm test` |

## Dynamic obstacles: the design and why
Two separate layers (as on real AMRs):
1. **Map layer** – a mover (> 0.3 m/s) is kept out of the static occupancy map and point cloud. Otherwise it smears ghost walls. An object that
   stops for > 1 s becomes a normal obstacle and the planner routes around it.
2. **Safety layer** – every tracked mover is predicted 3 s ahead and compared with the robot's predicted path.
   Time-to-collision < 3 s -> slow (35 %), < 1.2 s or inside the stop zone -> stop. *The "2–3 s" is a prediction horizon, not a rule for ignoring objects.*

Results (warehouse, 3 seeds, 600 s cap; robot pose is ground truth; same fleet and noise seeds in every row):

| Configuration | Time to finish | Coverage | Contact episodes / run | Contact time / run | Label-free segmentation accuracy |
|---|---|---|---|---|---|
| Full system (safety + map filter) | 425 ± 69 s | 94.3 % | **0.3 ± 0.6** | **0.1 s** | 65.0 % |
| Safety layer OFF | 408 ± 72 s | 94.3 % | 5.0 ± 1.7 | 7.8 s | 65.2 % |
| Map filter OFF (safety on) | 570 ± 26 s | 94.3 % | 0 | 0 | 59.9 % |
| No moving fleet (baseline) | 329 ± 19 s | 94.3 % | 0 | 0 | 66.4 % |

Reading: the safety layer removes ~95 % of contacts for ~4 % extra time; the map filter is worth ~5 points of segmentation accuracy and a faster finish.
Full per-metric tables, SLAM errors, ghost-cell analysis and the residual-contact analysis: `data/eval/warehouse_eval.md`.

## 3-minute live demo script
1. Open `/?env=warehouse` -> press **Demo tour** (90 s, self-narrating captions, Esc to stop).
2. While it runs, point at: trucks docking, forklift hand-offs, AMRs in the rack aisles, parcels on the overhead sorter, arm stacking a 12-carton pallet.
3. At the avoidance step: orange arrow = velocity x 3 s, red dot = predicted collision, panel shows SLOW/STOP + TTC.
4. Controls -> Dynamic obstacles: untick *Safety layer* -> robot drives into a forklift; untick *Filter movers* -> ghost obstacles appear in the occupancy map.
5. Open **KPI dashboard** -> **Download run report**. Switch the dropdown to *Underground cave* for the SLAM / segmentation story.

## Likely judge questions
* **"If something moves for only 2–3 s, isn't it ignored?"** Only by the *map* layer. The safety layer tracks it and predicts 3 s ahead; once it stops for > 1 s it is mapped as an obstacle.
* **"Is the pose real SLAM?"** In the web simulator the controller uses ground-truth pose; SLAM runs in shadow mode (odometry noise + scan matching + pose graph) and its ATE/RPE are reported. Closing the loop on the SLAM pose is future work.
* **"Is segmentation label-free?"** The cave and evaluation harness use the geometric segmenter and score it against simulator classes only for reporting. In the warehouse viewer, class colours come from ray-cast categories; the segmenter is scored offline in `evaluate-warehouse`.
* **"Does it run in Gazebo?"** SDF worlds, truth masks and launch options are generated and parse as XML; they have not been loaded in Gazebo in this environment.
* **"Detector?"** Simulated: class + oriented box from the ray cast. A real system would use a 3D detector / tracker; the tracking, prediction and control logic is the real part.

## Honest limitations
Ground-truth pose in the web controller; simulated detector; safety layer still allows rare contact (rotating forklifts, see `warehouse_eval.md`);
SLAM errors have heavy tails; 3 seeds only; Gazebo assets unverified in Gazebo; ceiling is not segmented because the LiDAR's +-15 deg field of view rarely sees it.

## Reproduce
```bash
npm ci && npm run build && npm test          # 43 tests
npm run validate:warehouse                   # overlaps, lane clearance, reachability
npm run sim:warehouse                        # headless exploration run
npm run evaluate:warehouse                   # multi-seed evaluation -> data/eval/warehouse_eval.*
npm run export-gazebo-warehouse              # SDF + ROS 2 config
```
