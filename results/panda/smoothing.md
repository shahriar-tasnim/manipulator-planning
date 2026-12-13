# Shortcutting vs STOMP

panda, 10 seeds per scene

Medians over seeds. Every method starts from the same RRT-Connect path. `motion` is the time-parameterised duration (1 rad/s, 2 rad/s² limits), `closest` the smallest arm-obstacle distance along it (capped at 5 cm), `post-processing` the time spent after RRT-Connect.


## tabletop

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 4.40 rad | 2.16 m | 7.1 s | 3.1 cm | – | – | 0/10 runs |
| shortcut | 1.92 rad | 0.91 m | 3.6 s | 1.1 cm | 26 ms | – | 0/10 runs |
| stomp | 3.54 rad | 1.57 m | 6.5 s | 1.8 cm | 1.85 s | 10/10 | 0/10 runs |
| shortcut+stomp | 1.51 rad | 0.99 m | 3.7 s | 1.8 cm | 1.88 s | 10/10 | 0/10 runs |

## shelf

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 14.50 rad | 4.13 m | 21.6 s | 1.3 cm | – | – | 0/10 runs |
| shortcut | 7.50 rad | 1.26 m | 10.7 s | 1.1 cm | 42 ms | – | 0/10 runs |
| stomp | 14.24 rad | 4.20 m | 22.0 s | 1.5 cm | 3.22 s | 9/10 | 0/10 runs |
| shortcut+stomp | 7.46 rad | 1.32 m | 10.4 s | 1.4 cm | 3.12 s | 8/10 | 0/10 runs |

## window

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 14.63 rad | 3.64 m | 21.6 s | 1.4 cm | – | – | 0/10 runs |
| shortcut | 5.37 rad | 0.87 m | 7.6 s | 1.2 cm | 36 ms | – | 0/10 runs |
| stomp | 14.05 rad | 3.32 m | 21.8 s | 1.5 cm | 5.73 s | 8/10 | 0/10 runs |
| shortcut+stomp | 5.30 rad | 0.85 m | 7.6 s | 1.5 cm | 1.91 s | 9/10 | 0/10 runs |
