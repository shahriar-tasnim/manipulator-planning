# Results overview

5 robots × 3 scenes × 11 planners. 10 seeds per cell (grid planners run once: they have no randomness), 10 s limit, timings from a 2-core cloud machine. Per-robot detail: `results/<robot>/`.

![success heatmap](overview.png)

## All 5 arms together: solved, 95% interval, median time to the first path

Randomised planners: 10 seeds per arm. Grid planners: one run per arm, so their interval is over arms, not seeds. The Wilson interval assumes every run has the same chance of success; pooling arms with different chances makes it slightly wider than necessary, never narrower.

| planner | Tabletop | Shelf | Window |
|---|---|---|---|
| RRT | 40/50 (67–89%) · 814 ms | 7/50 (7–26%) · 992 ms | 2/50 (1–13%) · 2.5 s |
| RRT-Connect | 50/50 (93–100%) · 2 ms | 50/50 (93–100%) · 45 ms | 50/50 (93–100%) · 188 ms |
| RRT* | 44/50 (76–94%) · 42 ms | 37/50 (60–84%) · 1.3 s | 15/50 (19–44%) · 2.7 s |
| Informed RRT* | 43/50 (74–93%) · 33 ms | 37/50 (60–84%) · 1.3 s | 18/50 (24–50%) · 2.7 s |
| PRM | 47/50 (84–98%) · 1.1 s | 8/50 (8–29%) · 3.1 s | 4/50 (3–19%) · 4.5 s |
| Lazy PRM | 50/50 (93–100%) · 211 ms | 17/50 (22–48%) · 1.5 s | 8/50 (8–29%) · 1.4 s |
| STOMP | 50/50 (93–100%) · 379 ms | 0/50 (0–7%) | 0/50 (0–7%) |
| RRT-Connect + STOMP | 50/50 (93–100%) · 2 ms | 50/50 (93–100%) · 53 ms | 50/50 (93–100%) · 174 ms |
| Dijkstra | 0/5 (0–43%) | 0/5 (0–43%) | 0/5 (0–43%) |
| A* | 5/5 (57–100%) · 89 ms | 2/5 (12–77%) · 7.0 s | 4/5 (38–96%) · 5.5 s |
| Weighted A* | 5/5 (57–100%) · 53 ms | 5/5 (57–100%) · 643 ms | 5/5 (57–100%) · 763 ms |

## Solved and median time to the first path, per arm

### Tabletop

| planner | xArm7 | Panda | UR5e | iiwa 14 | Gen3 |
|---|---:|---:|---:|---:|---:|
| RRT | 9/10 · 1.2 s | 8/10 · 4.2 s | 10/10 · 8 ms | 8/10 · 2.0 s | 5/10 · 2.3 s |
| RRT-Connect | 10/10 · 2 ms | 10/10 · 2 ms | 10/10 · 2 ms | 10/10 · 2 ms | 10/10 · 2 ms |
| RRT* | 8/10 · 482 ms | 10/10 · 9 ms | 10/10 · 32 ms | 9/10 · 2.0 s | 7/10 · 4.1 s |
| Informed RRT* | 8/10 · 513 ms | 10/10 · 8 ms | 10/10 · 27 ms | 9/10 · 2.0 s | 6/10 · 3.8 s |
| PRM | 10/10 · 648 ms | 10/10 · 483 ms | 10/10 · 1.4 s | 10/10 · 1.1 s | 7/10 · 3.8 s |
| Lazy PRM | 10/10 · 172 ms | 10/10 · 87 ms | 10/10 · 305 ms | 10/10 · 179 ms | 10/10 · 847 ms |
| STOMP | 10/10 · 547 ms | 10/10 · 664 ms | 10/10 · 350 ms | 10/10 · 323 ms | 10/10 · 414 ms |
| RRT-Connect + STOMP | 10/10 · 2 ms | 10/10 · 2 ms | 10/10 · 2 ms | 10/10 · 2 ms | 10/10 · 2 ms |
| Dijkstra | 0/1 | 0/1 | 0/1 | 0/1 | 0/1 |
| A* | 1/1 · 597 ms | 1/1 · 87 ms | 1/1 · 44 ms | 1/1 · 89 ms | 1/1 · 155 ms |
| Weighted A* | 1/1 · 66 ms | 1/1 · 70 ms | 1/1 · 8 ms | 1/1 · 41 ms | 1/1 · 53 ms |

### Shelf

| planner | xArm7 | Panda | UR5e | iiwa 14 | Gen3 |
|---|---:|---:|---:|---:|---:|
| RRT | 1/10 · 992 ms | 0/10 | 4/10 · 270 ms | 0/10 | 2/10 · 4.2 s |
| RRT-Connect | 10/10 · 26 ms | 10/10 · 30 ms | 10/10 · 14 ms | 10/10 · 458 ms | 10/10 · 335 ms |
| RRT* | 7/10 · 1.3 s | 9/10 · 1.2 s | 10/10 · 244 ms | 3/10 · 2.7 s | 8/10 · 4.5 s |
| Informed RRT* | 7/10 · 1.3 s | 9/10 · 1.2 s | 10/10 · 236 ms | 3/10 · 2.8 s | 8/10 · 4.6 s |
| PRM | 2/10 · 6.6 s | 0/10 | 5/10 · 1.7 s | 0/10 | 1/10 · 9.0 s |
| Lazy PRM | 3/10 · 1.4 s | 0/10 | 10/10 · 1.0 s | 2/10 · 1.4 s | 2/10 · 4.0 s |
| STOMP | 0/10 | 0/10 | 0/10 | 0/10 | 0/10 |
| RRT-Connect + STOMP | 10/10 · 43 ms | 10/10 · 31 ms | 10/10 · 17 ms | 10/10 · 465 ms | 10/10 · 343 ms |
| Dijkstra | 0/1 | 0/1 | 0/1 | 0/1 | 0/1 |
| A* | 0/1 | 0/1 | 0/1 | 1/1 · 6.5 s | 1/1 · 7.5 s |
| Weighted A* | 1/1 · 1.5 s | 1/1 · 273 ms | 1/1 · 23 ms | 1/1 · 961 ms | 1/1 · 643 ms |

### Window

| planner | xArm7 | Panda | UR5e | iiwa 14 | Gen3 |
|---|---:|---:|---:|---:|---:|
| RRT | 0/10 | 0/10 | 2/10 · 2.5 s | 0/10 | 0/10 |
| RRT-Connect | 10/10 · 204 ms | 10/10 · 135 ms | 10/10 · 32 ms | 10/10 · 314 ms | 10/10 · 498 ms |
| RRT* | 3/10 · 6.9 s | 3/10 · 2.8 s | 9/10 · 1.1 s | 0/10 | 0/10 |
| Informed RRT* | 6/10 · 7.2 s | 3/10 · 2.6 s | 9/10 · 1.1 s | 0/10 | 0/10 |
| PRM | 1/10 · 7.9 s | 0/10 | 3/10 · 3.0 s | 0/10 | 0/10 |
| Lazy PRM | 2/10 · 3.1 s | 0/10 | 6/10 · 1.0 s | 0/10 | 0/10 |
| STOMP | 0/10 | 0/10 | 0/10 | 0/10 | 0/10 |
| RRT-Connect + STOMP | 10/10 · 137 ms | 10/10 · 133 ms | 10/10 · 35 ms | 10/10 · 304 ms | 10/10 · 535 ms |
| Dijkstra | 0/1 | 0/1 | 0/1 | 0/1 | 0/1 |
| A* | 1/1 · 6.7 s | 1/1 · 3.2 s | 0/1 | 1/1 · 4.3 s | 1/1 · 6.9 s |
| Weighted A* | 1/1 · 810 ms | 1/1 · 763 ms | 1/1 · 140 ms | 1/1 · 1.3 s | 1/1 · 206 ms |

## Median joint path length after shortcutting (rad)

### Tabletop

| planner | xArm7 | Panda | UR5e | iiwa 14 | Gen3 |
|---|---:|---:|---:|---:|---:|
| RRT | 2.22 | 1.62 | 5.36 | 1.75 | 2.17 |
| RRT-Connect | 2.25 | 1.92 | 5.36 | 1.82 | 2.21 |
| RRT* | 1.92 | 1.51 | 5.36 | 1.72 | 1.98 |
| Informed RRT* | 1.56 | 1.26 | 5.36 | 1.46 | 1.74 |
| PRM | 2.19 | 1.65 | 5.36 | 1.79 | 1.74 |
| Lazy PRM | 2.19 | 1.65 | 5.36 | 1.79 | 1.85 |
| STOMP | 1.78 | 1.74 | 5.36 | 1.58 | 2.06 |
| RRT-Connect + STOMP | 2.02 | 1.86 | 5.36 | 1.71 | 2.13 |
| Dijkstra | – | – | – | – | – |
| A* | 1.75 | 1.42 | 5.36 | 1.50 | 1.63 |
| Weighted A* | 1.58 | 1.42 | 5.36 | 1.63 | 1.59 |

### Shelf

| planner | xArm7 | Panda | UR5e | iiwa 14 | Gen3 |
|---|---:|---:|---:|---:|---:|
| RRT | 7.06 | – | 8.54 | – | 7.98 |
| RRT-Connect | 7.79 | 7.50 | 8.17 | 6.81 | 9.67 |
| RRT* | 5.50 | 6.19 | 8.20 | 5.51 | 5.45 |
| Informed RRT* | 5.75 | 6.26 | 8.06 | 5.51 | 4.95 |
| PRM | 6.07 | – | 8.51 | – | 4.24 |
| Lazy PRM | 4.98 | – | 8.41 | 5.16 | 5.15 |
| STOMP | – | – | – | – | – |
| RRT-Connect + STOMP | 7.90 | 7.70 | 8.15 | 6.87 | 9.78 |
| Dijkstra | – | – | – | – | – |
| A* | – | – | – | 3.80 | 3.34 |
| Weighted A* | 4.00 | 6.80 | 7.69 | 3.81 | 4.10 |

### Window

| planner | xArm7 | Panda | UR5e | iiwa 14 | Gen3 |
|---|---:|---:|---:|---:|---:|
| RRT | – | – | 6.87 | – | – |
| RRT-Connect | 4.72 | 5.37 | 6.60 | 4.25 | 6.36 |
| RRT* | 4.15 | 4.87 | 6.96 | – | – |
| Informed RRT* | 4.31 | 4.09 | 6.86 | – | – |
| PRM | 6.61 | – | 7.14 | – | – |
| Lazy PRM | 5.51 | – | 7.11 | – | – |
| STOMP | – | – | – | – | – |
| RRT-Connect + STOMP | 4.58 | 4.66 | 6.61 | 4.02 | 6.27 |
| Dijkstra | – | – | – | – | – |
| A* | 3.16 | 4.19 | – | 2.87 | 3.99 |
| Weighted A* | 3.84 | 4.46 | 6.43 | 2.85 | 3.90 |

## Post-processing: joint path length / motion time, median of 10 seeds

Every method starts from the same RRT-Connect path; motion time uses the same limits (1 rad/s, 2 rad/s²).

### Tabletop

| robot | raw RRT-Connect | shortcut | STOMP | shortcut + STOMP |
|---|---:|---:|---:|---:|
| xArm7 | 4.42 rad / 7.0 s | 2.25 rad / 4.2 s | 3.69 rad / 6.4 s | 1.92 rad / 3.8 s |
| Panda | 4.40 rad / 7.1 s | 1.92 rad / 3.6 s | 3.54 rad / 6.5 s | 1.51 rad / 3.7 s |
| UR5e | 5.95 rad / 9.7 s | 5.36 rad / 9.0 s | 5.94 rad / 9.6 s | 5.36 rad / 9.0 s |
| iiwa 14 | 3.73 rad / 6.0 s | 1.82 rad / 3.4 s | 3.06 rad / 5.6 s | 1.66 rad / 3.5 s |
| Gen3 | 5.04 rad / 7.8 s | 2.21 rad / 4.2 s | 4.00 rad / 10.8 s | 2.02 rad / 7.5 s |

### Shelf

| robot | raw RRT-Connect | shortcut | STOMP | shortcut + STOMP |
|---|---:|---:|---:|---:|
| xArm7 | 15.99 rad / 22.6 s | 7.79 rad / 10.1 s | 15.61 rad / 23.5 s | 7.78 rad / 10.7 s |
| Panda | 14.50 rad / 21.6 s | 7.50 rad / 10.7 s | 14.24 rad / 22.0 s | 7.46 rad / 10.4 s |
| UR5e | 12.15 rad / 16.9 s | 8.17 rad / 10.7 s | 11.94 rad / 17.5 s | 8.20 rad / 10.8 s |
| iiwa 14 | 19.21 rad / 27.0 s | 6.81 rad / 9.9 s | 18.67 rad / 28.1 s | 6.72 rad / 9.9 s |
| Gen3 | 23.49 rad / 32.2 s | 9.67 rad / 12.5 s | 23.32 rad / 40.7 s | 9.23 rad / 14.6 s |

### Window

| robot | raw RRT-Connect | shortcut | STOMP | shortcut + STOMP |
|---|---:|---:|---:|---:|
| xArm7 | 13.61 rad / 20.2 s | 4.72 rad / 7.0 s | 13.41 rad / 20.5 s | 4.62 rad / 6.9 s |
| Panda | 14.63 rad / 21.6 s | 5.37 rad / 7.6 s | 14.05 rad / 21.8 s | 5.30 rad / 7.6 s |
| UR5e | 14.59 rad / 20.0 s | 6.60 rad / 8.7 s | 14.46 rad / 21.2 s | 6.64 rad / 8.7 s |
| iiwa 14 | 10.33 rad / 15.2 s | 4.25 rad / 6.2 s | 10.24 rad / 15.8 s | 3.55 rad / 5.7 s |
| Gen3 | 19.01 rad / 24.4 s | 6.36 rad / 9.4 s | 18.91 rad / 30.3 s | 6.15 rad / 13.9 s |

