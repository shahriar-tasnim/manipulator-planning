# Shortcutting vs STOMP

gen3, 10 seeds per scene

Medians over seeds. Every method starts from the same RRT-Connect path. `motion` is the time-parameterised duration (1 rad/s, 2 rad/s² limits), `closest` the smallest arm-obstacle distance along it (capped at 5 cm), `post-processing` the time spent after RRT-Connect.


## tabletop

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 5.04 rad | 2.33 m | 7.8 s | 5.0 cm | – | – | 0/10 runs |
| shortcut | 2.21 rad | 0.98 m | 4.2 s | 1.2 cm | 33 ms | – | 0/10 runs |
| stomp | 4.00 rad | 1.78 m | 10.8 s | 1.5 cm | 3.06 s | 10/10 | 0/10 runs |
| shortcut+stomp | 2.02 rad | 1.02 m | 7.5 s | 1.2 cm | 1.68 s | 9/10 | 0/10 runs |

## shelf

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 23.49 rad | 8.69 m | 32.2 s | 1.1 cm | – | – | 0/10 runs |
| shortcut | 9.67 rad | 2.12 m | 12.5 s | 1.1 cm | 75 ms | – | 0/10 runs |
| stomp | 23.32 rad | 8.63 m | 40.7 s | 1.2 cm | 3.80 s | 7/10 | 0/10 runs |
| shortcut+stomp | 9.23 rad | 2.11 m | 14.6 s | 1.3 cm | 3.05 s | 7/10 | 0/10 runs |

## window

| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw | 19.01 rad | 6.09 m | 24.4 s | 1.2 cm | – | – | 0/10 runs |
| shortcut | 6.36 rad | 1.00 m | 9.4 s | 1.3 cm | 60 ms | – | 0/10 runs |
| stomp | 18.91 rad | 6.05 m | 30.3 s | 1.4 cm | 3.23 s | 9/10 | 0/10 runs |
| shortcut+stomp | 6.15 rad | 0.90 m | 13.9 s | 2.5 cm | 2.26 s | 8/10 | 0/10 runs |
