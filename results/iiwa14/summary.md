# Benchmark summary

iiwa14, 10 seeds per cell, 10 s limit (RRT* variants refine 2 s after their first path)

Medians over successful runs. Path lengths are joint-space (rad); `raw` is the planner's own output, `shortcut` after 300 shortcutting iterations.


## tabletop

| planner | success | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|
| rrt | 8/10 | 2.02 s | 5.96 | 1.75 | 175,862 |
| rrt_connect | 10/10 | 2 ms | 3.73 | 1.82 | 167 |
| rrt_star | 9/10 | 2.04 s | 3.16 | 1.72 | 364,784 |
| informed_rrt_star | 9/10 | 1.98 s | 1.81 | 1.46 | 287,880 |
| prm | 10/10 | 1.12 s | 7.54 | 1.79 | 108,901 |
| lazy_prm | 10/10 | 179 ms | 7.54 | 1.79 | 4,532 |
| stomp | 10/10 | 323 ms | 5.43 | 1.58 | 3,620 |
| rrt_connect_stomp | 10/10 | 2 ms | 3.06 | 1.71 | 20,634 |
| dijkstra | 0/1 | – | – | – | – |
| astar | 1/1 | 89 ms | 2.46 | 1.50 | 5,286 |
| weighted_astar | 1/1 | 41 ms | 2.74 | 1.63 | 2,274 |

## shelf

| planner | success | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|
| rrt | 0/10 | – | – | – | – |
| rrt_connect | 10/10 | 458 ms | 19.21 | 6.81 | 35,096 |
| rrt_star | 3/10 | 2.65 s | 7.84 | 5.51 | 420,713 |
| informed_rrt_star | 3/10 | 2.78 s | 7.84 | 5.51 | 409,428 |
| prm | 0/10 | – | – | – | – |
| lazy_prm | 2/10 | 1.43 s | 9.92 | 5.16 | 16,088 |
| stomp | 0/10 | – | – | – | – |
| rrt_connect_stomp | 10/10 | 465 ms | 18.67 | 6.87 | 113,070 |
| dijkstra | 0/1 | – | – | – | – |
| astar | 1/1 | 6.52 s | 6.07 | 3.80 | 328,255 |
| weighted_astar | 1/1 | 961 ms | 7.06 | 3.81 | 48,118 |

## window

| planner | success | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|
| rrt | 0/10 | – | – | – | – |
| rrt_connect | 10/10 | 314 ms | 10.33 | 4.25 | 25,446 |
| rrt_star | 0/10 | – | – | – | – |
| informed_rrt_star | 0/10 | – | – | – | – |
| prm | 0/10 | – | – | – | – |
| lazy_prm | 0/10 | – | – | – | – |
| stomp | 0/10 | – | – | – | – |
| rrt_connect_stomp | 10/10 | 304 ms | 10.24 | 4.02 | 63,282 |
| dijkstra | 0/1 | – | – | – | – |
| astar | 1/1 | 4.27 s | 5.42 | 2.87 | 290,535 |
| weighted_astar | 1/1 | 1.29 s | 6.62 | 2.85 | 86,818 |

dijkstra, astar, weighted_astar: no randomness, so one run per scene instead of one per seed.
