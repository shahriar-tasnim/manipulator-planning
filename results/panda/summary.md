# Benchmark summary

panda, 10 seeds per cell, 10 s limit (RRT* variants refine 2 s after their first path)

Medians over successful runs. Path lengths are joint-space (rad); `raw` is the planner's own output, `shortcut` after 300 shortcutting iterations. `95% CI` is the Wilson interval for the success rate.


## tabletop

| planner | success | 95% CI | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|---:|
| rrt | 8/10 | 49–94% | 4.24 s | 11.78 | 1.62 | 354,619 |
| rrt_connect | 10/10 | 72–100% | 2 ms | 4.40 | 1.92 | 202 |
| rrt_star | 10/10 | 72–100% | 9 ms | 3.11 | 1.51 | 237,698 |
| informed_rrt_star | 10/10 | 72–100% | 8 ms | 1.54 | 1.26 | 95,504 |
| prm | 10/10 | 72–100% | 483 ms | 7.61 | 1.65 | 64,222 |
| lazy_prm | 10/10 | 72–100% | 87 ms | 7.61 | 1.65 | 2,766 |
| stomp | 10/10 | 72–100% | 664 ms | 3.41 | 1.74 | 7,322 |
| rrt_connect_stomp | 10/10 | 72–100% | 2 ms | 3.54 | 1.86 | 30,133 |
| dijkstra | 0/1 | 0–79% | – | – | – | – |
| astar | 1/1 | 21–100% | 87 ms | 2.25 | 1.42 | 6,805 |
| weighted_astar | 1/1 | 21–100% | 70 ms | 2.25 | 1.42 | 5,267 |

## shelf

| planner | success | 95% CI | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|---:|
| rrt | 0/10 | 0–28% | – | – | – | – |
| rrt_connect | 10/10 | 72–100% | 30 ms | 14.50 | 7.50 | 2,405 |
| rrt_star | 9/10 | 60–98% | 1.21 s | 8.54 | 6.19 | 385,669 |
| informed_rrt_star | 9/10 | 60–98% | 1.24 s | 8.15 | 6.26 | 391,649 |
| prm | 0/10 | 0–28% | – | – | – | – |
| lazy_prm | 0/10 | 0–28% | – | – | – | – |
| stomp | 0/10 | 0–28% | – | – | – | – |
| rrt_connect_stomp | 10/10 | 72–100% | 31 ms | 14.24 | 7.70 | 55,644 |
| dijkstra | 0/1 | 0–79% | – | – | – | – |
| astar | 0/1 | 0–79% | – | – | – | – |
| weighted_astar | 1/1 | 21–100% | 273 ms | 12.45 | 6.80 | 20,485 |

## window

| planner | success | 95% CI | time to first path | raw length | shortcut length | collision checks |
|---|---:|---:|---:|---:|---:|---:|
| rrt | 0/10 | 0–28% | – | – | – | – |
| rrt_connect | 10/10 | 72–100% | 135 ms | 14.63 | 5.37 | 14,408 |
| rrt_star | 3/10 | 11–60% | 2.76 s | 5.73 | 4.87 | 498,867 |
| informed_rrt_star | 3/10 | 11–60% | 2.59 s | 5.78 | 4.09 | 494,302 |
| prm | 0/10 | 0–28% | – | – | – | – |
| lazy_prm | 0/10 | 0–28% | – | – | – | – |
| stomp | 0/10 | 0–28% | – | – | – | – |
| rrt_connect_stomp | 10/10 | 72–100% | 133 ms | 14.09 | 4.66 | 184,060 |
| dijkstra | 0/1 | 0–79% | – | – | – | – |
| astar | 1/1 | 21–100% | 3.24 s | 6.88 | 4.19 | 302,062 |
| weighted_astar | 1/1 | 21–100% | 763 ms | 9.42 | 4.46 | 71,328 |

dijkstra, astar, weighted_astar: no randomness, so one run per scene instead of one per seed.
