# Shortcutting vs STOMP

ur5e, 10 seeds per scene

Medians over seeds. Every method starts from the same RRT-Connect path. `motion` is the time-parameterised duration (1 rad/s, 2 rad/s² limits), `closest` the smallest arm-obstacle distance along it (capped at 5 cm), `post-processing` the time spent after RRT-Connect.


## tabletop

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 5.95 rad | 3.24 m | 9.7 s | 5.0 cm | – | – | 0/10 runs |
| shortcut | 5.36 rad | 3.04 m | 9.0 s | 5.0 cm | 220 ms | – | 0/10 runs |
| stomp | 5.94 rad | 3.30 m | 9.6 s | 5.0 cm | 873 ms | 10/10 | 0/10 runs |
| shortcut+stomp | 5.36 rad | 3.04 m | 9.0 s | 5.0 cm | 846 ms | 0/10 | 0/10 runs |

## shelf

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 12.15 rad | 5.11 m | 16.9 s | 1.6 cm | – | – | 0/10 runs |
| shortcut | 8.17 rad | 4.17 m | 10.7 s | 1.3 cm | 173 ms | – | 0/10 runs |
| stomp | 11.94 rad | 5.07 m | 17.5 s | 1.5 cm | 7.80 s | 9/10 | 0/10 runs |
| shortcut+stomp | 8.20 rad | 4.17 m | 10.8 s | 1.4 cm | 2.30 s | 6/10 | 0/10 runs |

## window

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 14.59 rad | 4.61 m | 20.0 s | 1.6 cm | – | – | 0/10 runs |
| shortcut | 6.60 rad | 1.20 m | 8.7 s | 1.0 cm | 65 ms | – | 0/10 runs |
| stomp | 14.46 rad | 4.58 m | 21.2 s | 1.8 cm | 2.69 s | 9/10 | 0/10 runs |
| shortcut+stomp | 6.64 rad | 1.22 m | 8.7 s | 1.8 cm | 2.62 s | 7/10 | 0/10 runs |
