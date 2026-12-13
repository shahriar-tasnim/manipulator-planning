# Shortcutting vs STOMP

iiwa14, 10 seeds per scene

Medians over seeds. Every method starts from the same RRT-Connect path. `motion` is the time-parameterised duration (1 rad/s, 2 rad/s² limits), `closest` the smallest arm-obstacle distance along it (capped at 5 cm), `post-processing` the time spent after RRT-Connect.


## tabletop

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 3.73 rad | 1.88 m | 6.0 s | 4.3 cm | – | – | 0/10 runs |
| shortcut | 1.82 rad | 0.92 m | 3.4 s | 1.2 cm | 32 ms | – | 0/10 runs |
| stomp | 3.06 rad | 1.54 m | 5.6 s | 2.0 cm | 1.37 s | 10/10 | 0/10 runs |
| shortcut+stomp | 1.66 rad | 0.99 m | 3.5 s | 1.9 cm | 1.62 s | 10/10 | 0/10 runs |

## shelf

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 19.21 rad | 7.97 m | 27.0 s | 1.4 cm | – | – | 0/10 runs |
| shortcut | 6.81 rad | 2.00 m | 9.9 s | 1.2 cm | 52 ms | – | 0/10 runs |
| stomp | 18.67 rad | 7.57 m | 28.1 s | 1.4 cm | 4.27 s | 8/10 | 0/10 runs |
| shortcut+stomp | 6.72 rad | 2.00 m | 9.9 s | 1.7 cm | 3.16 s | 8/10 | 0/10 runs |

## window

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 10.33 rad | 3.18 m | 15.2 s | 1.6 cm | – | – | 0/10 runs |
| shortcut | 4.25 rad | 0.75 m | 6.2 s | 1.3 cm | 56 ms | – | 0/10 runs |
| stomp | 10.24 rad | 3.08 m | 15.8 s | 2.5 cm | 2.51 s | 10/10 | 0/10 runs |
| shortcut+stomp | 3.55 rad | 0.74 m | 5.7 s | 3.4 cm | 2.08 s | 9/10 | 0/10 runs |
