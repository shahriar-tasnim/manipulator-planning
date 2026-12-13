# Benchmark summary

xarm7, 10 seeds per cell, 10 s limit (RRT* variants refine 2 s after their first path)

Medians over successful runs. Path lengths are joint-space (rad); `raw` is the planner's own output, `shortcut` after 300 shortcutting iterations.


## tabletop

| planner | success | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|
| rrt | 9/10 | 1.16 s | 9.12 | 2.22 | 131,910 |
| rrt_connect | 10/10 | 2 ms | 4.42 | 2.25 | 195 |
| rrt_star | 8/10 | 482 ms | 3.26 | 1.92 | 292,756 |
| informed_rrt_star | 8/10 | 513 ms | 1.86 | 1.56 | 182,098 |
| prm | 10/10 | 648 ms | 17.41 | 2.19 | 73,743 |
| lazy_prm | 10/10 | 172 ms | 17.41 | 2.19 | 4,692 |
| stomp | 10/10 | 547 ms | 5.05 | 1.78 | 5,310 |
| rrt_connect_stomp | 10/10 | 2 ms | 3.69 | 2.02 | 40,030 |
| dijkstra | 0/1 | – | – | – | – |
| astar | 1/1 | 597 ms | 3.37 | 1.75 | 48,460 |
| weighted_astar | 1/1 | 66 ms | 3.37 | 1.58 | 5,149 |

## shelf

| planner | success | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|
| rrt | 1/10 | 992 ms | 19.50 | 7.06 | 109,307 |
| rrt_connect | 10/10 | 26 ms | 15.99 | 7.79 | 1,629 |
| rrt_star | 7/10 | 1.31 s | 9.36 | 5.50 | 379,564 |
| informed_rrt_star | 7/10 | 1.30 s | 8.10 | 5.75 | 380,699 |
| prm | 2/10 | 6.63 s | 14.95 | 6.07 | 766,760 |
| lazy_prm | 3/10 | 1.39 s | 14.56 | 4.98 | 17,110 |
| stomp | 0/10 | – | – | – | – |
| rrt_connect_stomp | 10/10 | 43 ms | 15.71 | 7.90 | 53,464 |
| dijkstra | 0/1 | – | – | – | – |
| astar | 0/1 | – | – | – | – |
| weighted_astar | 1/1 | 1.53 s | 8.81 | 4.00 | 93,017 |

## window

| planner | success | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|
| rrt | 0/10 | – | – | – | – |
| rrt_connect | 10/10 | 204 ms | 13.61 | 4.72 | 10,123 |
| rrt_star | 3/10 | 6.88 s | 4.71 | 4.15 | 449,988 |
| informed_rrt_star | 6/10 | 7.21 s | 6.88 | 4.31 | 675,263 |
| prm | 1/10 | 7.91 s | 10.87 | 6.61 | 838,780 |
| lazy_prm | 2/10 | 3.06 s | 10.89 | 5.51 | 23,444 |
| stomp | 0/10 | – | – | – | – |
| rrt_connect_stomp | 10/10 | 137 ms | 13.41 | 4.58 | 86,620 |
| dijkstra | 0/1 | – | – | – | – |
| astar | 1/1 | 6.74 s | 5.50 | 3.16 | 560,482 |
| weighted_astar | 1/1 | 810 ms | 7.49 | 3.84 | 66,275 |

dijkstra, astar, weighted_astar: no randomness, so one run per scene instead of one per seed.
