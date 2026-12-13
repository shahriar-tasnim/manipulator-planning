# Shortcutting vs STOMP

xarm7, 10 seeds per scene

Medians over seeds. Every method starts from the same RRT-Connect path. `motion` is the time-parameterised duration (1 rad/s, 2 rad/s² limits), `closest` the smallest arm-obstacle distance along it (capped at 5 cm), `post-processing` the time spent after RRT-Connect.


## tabletop

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 4.42 rad | 1.75 m | 7.0 s | 3.5 cm | – | – | 0/10 runs |
| shortcut | 2.25 rad | 0.91 m | 4.2 s | 1.3 cm | 26 ms | – | 0/10 runs |
| stomp | 3.69 rad | 1.61 m | 6.4 s | 1.5 cm | 2.31 s | 10/10 | 0/10 runs |
| shortcut+stomp | 1.92 rad | 0.96 m | 3.8 s | 1.8 cm | 1.70 s | 10/10 | 0/10 runs |

## shelf

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 15.99 rad | 4.42 m | 22.6 s | 1.4 cm | – | – | 0/10 runs |
| shortcut | 7.79 rad | 1.70 m | 10.1 s | 1.0 cm | 42 ms | – | 0/10 runs |
| stomp | 15.61 rad | 4.43 m | 23.5 s | 1.6 cm | 3.40 s | 9/10 | 0/10 runs |
| shortcut+stomp | 7.78 rad | 1.70 m | 10.7 s | 1.3 cm | 1.74 s | 7/10 | 0/10 runs |

## window

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 13.61 rad | 3.41 m | 20.2 s | 1.3 cm | – | – | 0/10 runs |
| shortcut | 4.72 rad | 0.87 m | 7.0 s | 1.2 cm | 46 ms | – | 0/10 runs |
| stomp | 13.41 rad | 3.25 m | 20.5 s | 1.7 cm | 4.36 s | 10/10 | 0/10 runs |
| shortcut+stomp | 4.62 rad | 0.83 m | 6.9 s | 1.4 cm | 1.51 s | 9/10 | 0/10 runs |
