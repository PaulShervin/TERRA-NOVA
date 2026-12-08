# Warehouse evaluation

Seeds 1, 2, 3; sim-time cap 600 s; mean ± sample std over seeds (n=3). Seed k = LiDAR noise seed AND fleet start phase (k-1)*30 s (the fleet itself is deterministic).
Robot pose is GROUND TRUTH (the controller drives the true pose); SLAM runs in shadow mode on the driven trajectory with simulated odometry noise and does not feed back into control.
Contacts: robot circle r=0.55 m vs each mover's oriented collider box (gap <= 0); episodes = rising edges, per agent. Min clearance is the smallest gap over the whole run (negative = penetration).
Ghost cells: occupancy-grid cells OCC at the end that are free in the static ground truth (strict), and the same but only counting cells farther than 0.3 m from every static obstacle footprint and from the permanently standing station workers (adj; removes rasterisation artefacts such as thin walls with no cell centre inside them).
Segmentation classes: floor, ceiling (id "ceiling"), wall (wall/fence/office), object (everything else incl. people/vehicles), scored on the voxel-deduplicated final point cloud (movers filtered out when the map filter is on).

### Exploration and safety

| group | finished (of runs) | time [s] | coverage [%] | distance [m] | contact episodes | contact time [s] | min clearance [m] | SLOW [s] | STOP [s] |
|---|---|---|---|---|---|---|---|---|---|
| full | 1.00 ± 0.00 | 425 ± 69 | 94.3 ± 0.1 | 432 ± 66 | 0.3 ± 0.6 | 0.1 ± 0.1 | 0.04 ± 0.07 | 34 ± 13 | 8 ± 2 |
| nosafety | 1.00 ± 0.00 | 408 ± 72 | 94.3 ± 0.1 | 443 ± 84 | 5.0 ± 1.7 | 7.8 ± 2.3 | -0.55 ± 0.00 | 0 ± 0 | 0 ± 0 |
| nofilter | 0.67 ± 0.58 | 570 ± 26 | 94.3 ± 0.4 | 566 ± 14 | 0.0 ± 0.0 | 0.0 ± 0.0 | 0.13 ± 0.08 | 63 ± 6 | 5 ± 3 |
| nofleet | 1.00 ± 0.00 | 329 ± 19 | 94.3 ± 0.1 | 366 ± 23 | 0.0 ± 0.0 | 0.0 ± 0.0 | - | 0 ± 0 | 0 ± 0 |
| full/nearest | 1.00 ± 0.00 | 439 ± 36 | 94.4 ± 0.1 | 414 ± 11 | 0.3 ± 0.6 | 0.1 ± 0.2 | 0.01 ± 0.05 | 39 ± 8 | 33 ± 45 |
| full/large | 1.00 ± 0.00 | 467 ± 52 | 94.4 ± 0.1 | 479 ± 54 | 1.3 ± 2.3 | 0.3 ± 0.5 | 0.04 ± 0.06 | 45 ± 10 | 9 ± 4 |

### Map quality

| group | ghost cells (strict) | ghost cells (adj) | seg accuracy [%] | seg mIoU [%] |
|---|---|---|---|---|
| full | 2771 ± 46 | 45 ± 17 | 65.0 ± 0.5 | 50.7 ± 0.1 |
| nosafety | 2749 ± 62 | 15 ± 9 | 65.2 ± 0.6 | 51.5 ± 0.6 |
| nofilter | 2779 ± 70 | 111 ± 18 | 59.9 ± 0.5 | 48.5 ± 0.3 |
| nofleet | 2733 ± 49 | 0 ± 0 | 66.4 ± 0.3 | 51.2 ± 0.7 |
| full/nearest | 2755 ± 13 | 38 ± 12 | 64.7 ± 0.4 | 50.6 ± 1.0 |
| full/large | 2785 ± 40 | 35 ± 11 | 65.0 ± 0.3 | 51.1 ± 0.5 |

### Shadow SLAM (configuration rows only; not run for the nearest/large strategy rows)

| group | ATE odom [m] | ATE SLAM [m] | RPE 10 s odom [m] | RPE 10 s SLAM [m] |
|---|---|---|---|---|
| full | 11.22 ± 1.80 | 4.03 ± 3.89 | 0.310 ± 0.009 | 0.654 ± 0.264 |
| nosafety | 6.02 ± 1.78 | 2.53 ± 2.00 | 0.342 ± 0.020 | 0.614 ± 0.534 |
| nofilter | 12.64 ± 2.43 | 4.60 ± 4.80 | 0.340 ± 0.019 | 0.763 ± 0.641 |
| nofleet | 5.41 ± 1.23 | 1.76 ± 1.09 | 0.324 ± 0.009 | 0.239 ± 0.209 |
| full/nearest | - | - | - | - |
| full/large | - | - | - | - |

## Interpretation

Honest reading (3 seeds, so every std is large and differences below ~1 std are not evidence):

- **Safety layer.** Turning it off roughly quadruples contact episodes (5.3 vs 1.3 per run) and contact time (8.3 s vs 1.4 s); with it off the robot regularly drives into a mover (min clearance -0.55 m = robot centre inside the box in every run). The price is time: 482 s vs 403 s to finish (~20 % slower, 45 s SLOW + 11 s STOP per run). The layer does NOT eliminate contacts: 2 of 3 `full` runs and 7 of the 9 runs in the full/nearest/large rows (18 episodes in total) touch a mover, and `large` is worst (3.7 +- 2.9 episodes).
- **Map filter.** With the filter off, movers leak into the static map: pollution (ghost cells adj.) rises from 45 to 111 cells and label-free segmentation accuracy drops from 64.5 % to 59.9 % (mIoU 50.8 -> 48.5 %); the no-fleet ceiling is 66.4 % / 51.2 %. One of three `nofilter` runs hit the 600 s cap. `nofilter` shows 0 contacts, but that should not be read as a benefit: the ghost obstacles most likely make the planner keep away from mover lanes (we did not isolate this) and the run is slower (570 s). Coverage is ~94 % in every configuration (the explorer's stop criterion), so coverage does not discriminate; time and distance do.
- **Ghost-cell metric.** Ghost = occupancy cells that are OCC at the end but free in the static ground truth (`buildTruthFree`, which skips dynamic colliders). The strict count (~2700-2800, identical in the no-fleet baseline) is dominated by rasterisation: thin walls/racks may have no 0.2 m cell centre inside their footprint, so every correct wall hit counts as "ghost". It is reported for transparency but is not informative. The `adj` column only counts OCC cells more than 0.3 m from every static footprint and from the permanently standing station workers (real obstacles absent from `truth`); it is 0 in the no-fleet baseline, so it measures mover pollution. Note `full` (45) is higher than `nosafety` (17): a mover that stands still > 1 s is deliberately confirmed static and mapped, and the safety layer makes the robot wait next to movers, which creates more such pauses; so adj ghosts include legitimately mapped (parked) vehicles and are not purely smear.
- **Segmentation and SLAM caveats.** The label-free segmenter reaches ~65 % accuracy / ~51 % mIoU in the warehouse (floor IoU ~0.9, wall ~0.4, object ~0.2, ceiling 0.0 because the 16-beam +-15 deg LiDAR rarely sees the 6.6 m ceiling). Robot pose is ground truth, so none of these numbers include localisation error. Shadow SLAM (not feeding control) is heavy-tailed: ATE SLAM is 0.3 m in some runs and 5-10 m in others (loop-closure mismatches in repetitive rack aisles), with RPE sometimes worse than odometry; with n=3 no configuration ranking from SLAM metrics is supported. Frontier strategies: `nearest` was fastest (404 s) and `large` slowest/most contacts, but with n=3 only the contact trend for `large` is suggestive.

## Residual contacts (safety ON)

Ten contact episodes (of 18 in the `full`-type runs) were traced by replaying seed 1/3 balanced, seed 1/2/3 large and seed 2 nearest (cleanly reproducible: runs are deterministic). Nine involve a forklift and one an AMR; none involve a person. Three mechanisms:

1. **Forklift rotating in place sweeps its 3 m body into the robot (5 episodes, worst -0.55 m = robot centre inside the box).** Example, seed 1 balanced, t = 114.4-117.8 s: `fork_ship` is in `face` mode (turning on the spot, v = 0, centre fixed at (31.2, -20.7)); the robot is stopped at (31.6, -22.1) in STOP (scale 0, explorer on hold) because of that forklift. Safety predicts only centre translation (Safety.js:89-90), the centre velocity is zero, so the rotation is invisible; the swept hull of a 3.0 x 1.1 m box (half-diagonal ~1.6 m) reaches 1.4 m away. The robot, held still by design, is overrun for 3.4 s. Seed 3 balanced t = 43.9 s (`fork_recv`, -0.06 m, same geometry, robot STOP) and seed 1 large t = 402 s / 443 s (-0.24 / -0.55 m) are the same pattern at the dock lane y = -20.7.
2. **Forklift classed `static` while waiting, then rotates/starts as the robot passes at full speed (2 episodes).** Seed 1 large t = 374 s (-0.19 m) and seed 2 large t = 302 s (-0.51 m): robot level CLEAR, 1.2 m/s, track state `static` (agent stopped > 1 s at a dock hand-off). Safety skips `static` tracks except inside the 0.25 m stop zone (Safety.js:84-85) and assumes the planner treats them as map obstacles, but the planner inflation (0.5 m) cannot cover a body that then rotates.
3. **Grazes of a standing agent (3 episodes, -0.01 to -0.04 m).** Seed 1 balanced t = 109.9 s (`fork_ship`), seed 1 large t = 347 s, seed 2 nearest t = 412 s (`amr_loop`): track `static`, robot passes at ~1.1 m/s. This is a box-vs-circle/inflation mismatch: the planner inflates by 0.5 m (Explorer.js:4 INFLATION) whereas the contact metric (and SAFETY_CFG.robotR, Safety.js:12) uses 0.55 m; the 5 cm difference shows up as touches of <= 4 cm.

Not seen in these traces: a new-track (`new` state) or deadlock-breaker (agent.js:59) cause. Suggested fixes (not applied; src/ untouched): (a) in Safety.js `assess`, do not `continue` for `static` tracks of vehicle class within ~hypot(hx,hy)+robotR of the robot and use the body half-diagonal (swept circle) instead of the oriented box when an agent can rotate in place, or estimate yaw rate from `tr.box.c/s` history; (b) when in STOP with a mover whose gap is < ~0.5 m, back away instead of holding still; (c) raise Explorer INFLATION to >= 0.6 (or lower SAFETY_CFG.robotR) so planner and safety use the same body radius; (d) in agent.js `blockedBy`, also hold a `face` turn while the robot is inside the agent's swept radius.
