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
| full/nearest | 1.00 ± 0.00 | 439 ± 36 | 94.4 ± 0.1 | 414 ± 11 | 0.3 ± 0.6 | 0.1 ± 0.2 | 0.01 ± 0.05 | 39 ± 8 | 33 ± 45 |
| full/large | 1.00 ± 0.00 | 467 ± 52 | 94.4 ± 0.1 | 479 ± 54 | 1.3 ± 2.3 | 0.3 ± 0.5 | 0.04 ± 0.06 | 45 ± 10 | 9 ± 4 |

### Map quality

| group | ghost cells (strict) | ghost cells (adj) | seg accuracy [%] | seg mIoU [%] |
|---|---|---|---|---|
| full | 2771 ± 46 | 45 ± 17 | 65.0 ± 0.5 | 50.7 ± 0.1 |
| nosafety | 2749 ± 62 | 15 ± 9 | 65.2 ± 0.6 | 51.5 ± 0.6 |
| full/nearest | 2755 ± 13 | 38 ± 12 | 64.7 ± 0.4 | 50.6 ± 1.0 |
| full/large | 2785 ± 40 | 35 ± 11 | 65.0 ± 0.3 | 51.1 ± 0.5 |
