# Benchmark summary

gen3, 10 seeds per cell, 10 s limit (RRT* variants refine 2 s after their first path)

Medians over successful runs. Path lengths are joint-space (rad); `raw` is the planner's own output, `shortcut` after 300 shortcutting iterations. `95% CI` is the Wilson interval for the success rate.


## tabletop

| planner | success | 95% CI | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|---:|
| rrt | 5/10 | 24–76% | 2.31 s | 3.24 | 2.17 | 187,689 |
| rrt_connect | 10/10 | 72–100% | 2 ms | 5.04 | 2.21 | 166 |
| rrt_star | 7/10 | 40–89% | 4.07 s | 3.82 | 1.98 | 518,728 |
| informed_rrt_star | 6/10 | 31–83% | 3.82 s | 1.99 | 1.74 | 444,066 |
| prm | 7/10 | 40–89% | 3.81 s | 15.54 | 1.74 | 336,897 |
| lazy_prm | 10/10 | 72–100% | 847 ms | 12.24 | 1.85 | 12,070 |
| stomp | 10/10 | 72–100% | 414 ms | 9.34 | 2.06 | 3,754 |
| rrt_connect_stomp | 10/10 | 72–100% | 2 ms | 4.00 | 2.13 | 50,638 |
| dijkstra | 0/1 | 0–79% | – | – | – | – |
| astar | 1/1 | 21–100% | 155 ms | 2.65 | 1.63 | 9,411 |
| weighted_astar | 1/1 | 21–100% | 53 ms | 2.78 | 1.59 | 3,027 |

## shelf

| planner | success | 95% CI | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|---:|
| rrt | 2/10 | 6–51% | 4.21 s | 20.59 | 7.98 | 295,346 |
| rrt_connect | 10/10 | 72–100% | 335 ms | 23.49 | 9.67 | 24,390 |
| rrt_star | 8/10 | 49–94% | 4.52 s | 8.62 | 5.45 | 579,054 |
| informed_rrt_star | 8/10 | 49–94% | 4.64 s | 8.59 | 4.95 | 577,480 |
| prm | 1/10 | 2–40% | 9.02 s | 15.99 | 4.24 | 755,886 |
| lazy_prm | 2/10 | 6–51% | 3.99 s | 12.93 | 5.15 | 28,839 |
| stomp | 0/10 | 0–28% | – | – | – | – |
| rrt_connect_stomp | 10/10 | 72–100% | 343 ms | 23.32 | 9.78 | 98,611 |
| dijkstra | 0/1 | 0–79% | – | – | – | – |
| astar | 1/1 | 21–100% | 7.54 s | 5.78 | 3.34 | 386,331 |
| weighted_astar | 1/1 | 21–100% | 643 ms | 6.88 | 4.10 | 28,979 |

## window

| planner | success | 95% CI | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|---:|
| rrt | 0/10 | 0–28% | – | – | – | – |
| rrt_connect | 10/10 | 72–100% | 498 ms | 19.01 | 6.36 | 39,012 |
| rrt_star | 0/10 | 0–28% | – | – | – | – |
| informed_rrt_star | 0/10 | 0–28% | – | – | – | – |
| prm | 0/10 | 0–28% | – | – | – | – |
| lazy_prm | 0/10 | 0–28% | – | – | – | – |
| stomp | 0/10 | 0–28% | – | – | – | – |
| rrt_connect_stomp | 10/10 | 72–100% | 535 ms | 18.91 | 6.27 | 98,402 |
| dijkstra | 0/1 | 0–79% | – | – | – | – |
| astar | 1/1 | 21–100% | 6.93 s | 6.85 | 3.99 | 476,676 |
| weighted_astar | 1/1 | 21–100% | 206 ms | 7.62 | 3.90 | 14,599 |

dijkstra, astar, weighted_astar: no randomness, so one run per scene instead of one per seed.
