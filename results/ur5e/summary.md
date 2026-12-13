# Benchmark summary

ur5e, 10 seeds per cell, 10 s limit (RRT* variants refine 2 s after their first path)

Medians over successful runs. Path lengths are joint-space (rad); `raw` is the planner's own output, `shortcut` after 300 shortcutting iterations. `95% CI` is the Wilson interval for the success rate.


## tabletop

| planner | success | 95% CI | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|---:|
| rrt | 10/10 | 72–100% | 8 ms | 8.25 | 5.36 | 770 |
| rrt_connect | 10/10 | 72–100% | 2 ms | 5.95 | 5.36 | 218 |
| rrt_star | 10/10 | 72–100% | 32 ms | 6.05 | 5.36 | 164,525 |
| informed_rrt_star | 10/10 | 72–100% | 27 ms | 5.93 | 5.36 | 144,458 |
| prm | 10/10 | 72–100% | 1.38 s | 13.53 | 5.36 | 125,458 |
| lazy_prm | 10/10 | 72–100% | 305 ms | 13.53 | 5.36 | 7,463 |
| stomp | 10/10 | 72–100% | 350 ms | 8.59 | 5.36 | 3,700 |
| rrt_connect_stomp | 10/10 | 72–100% | 2 ms | 5.94 | 5.36 | 12,662 |
| dijkstra | 0/1 | 0–79% | – | – | – | – |
| astar | 1/1 | 21–100% | 44 ms | 6.57 | 5.36 | 3,419 |
| weighted_astar | 1/1 | 21–100% | 8 ms | 6.57 | 5.36 | 593 |

## shelf

| planner | success | 95% CI | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|---:|
| rrt | 4/10 | 17–69% | 270 ms | 13.96 | 8.54 | 22,477 |
| rrt_connect | 10/10 | 72–100% | 14 ms | 12.15 | 8.17 | 1,010 |
| rrt_star | 10/10 | 72–100% | 244 ms | 10.33 | 8.20 | 184,061 |
| informed_rrt_star | 10/10 | 72–100% | 236 ms | 9.96 | 8.06 | 191,973 |
| prm | 5/10 | 24–76% | 1.75 s | 16.43 | 8.51 | 164,393 |
| lazy_prm | 10/10 | 72–100% | 1.00 s | 13.95 | 8.41 | 18,734 |
| stomp | 0/10 | 0–28% | – | – | – | – |
| rrt_connect_stomp | 10/10 | 72–100% | 17 ms | 11.94 | 8.15 | 120,857 |
| dijkstra | 0/1 | 0–79% | – | – | – | – |
| astar | 0/1 | 0–79% | – | – | – | – |
| weighted_astar | 1/1 | 21–100% | 23 ms | 14.45 | 7.69 | 1,490 |

## window

| planner | success | 95% CI | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|---:|
| rrt | 2/10 | 6–51% | 2.53 s | 12.26 | 6.87 | 158,946 |
| rrt_connect | 10/10 | 72–100% | 32 ms | 14.59 | 6.60 | 2,334 |
| rrt_star | 9/10 | 60–98% | 1.06 s | 9.05 | 6.96 | 224,536 |
| informed_rrt_star | 9/10 | 60–98% | 1.06 s | 9.12 | 6.86 | 246,424 |
| prm | 3/10 | 11–60% | 3.02 s | 12.45 | 7.14 | 268,029 |
| lazy_prm | 6/10 | 31–83% | 1.03 s | 11.20 | 7.11 | 20,633 |
| stomp | 0/10 | 0–28% | – | – | – | – |
| rrt_connect_stomp | 10/10 | 72–100% | 35 ms | 14.46 | 6.61 | 40,973 |
| dijkstra | 0/1 | 0–79% | – | – | – | – |
| astar | 0/1 | 0–79% | – | – | – | – |
| weighted_astar | 1/1 | 21–100% | 140 ms | 13.20 | 6.43 | 10,044 |

dijkstra, astar, weighted_astar: no randomness, so one run per scene instead of one per seed.
