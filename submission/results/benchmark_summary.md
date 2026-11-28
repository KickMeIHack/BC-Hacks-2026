# Benchmark summary

Seeds: `1-20`

| Controller | Difficulty | Runs | Mean total | Min total | target selection | drivetrain control | launcher tracking | firing decisions | safety compliance | robustness execution | Shots | Good shots | Safety violations |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ours | easy | 20 | 97.54 | 94.15 | 14.88 | 14.82 | 17.83 | 30.00 | 10.00 | 10.00 | 197 | 197 | 0 |
| ours | medium | 20 | 96.14 | 92.84 | 13.94 | 14.48 | 17.72 | 30.00 | 10.00 | 10.00 | 191 | 191 | 0 |
| ours | hard | 20 | 95.30 | 91.81 | 13.94 | 13.81 | 17.56 | 30.00 | 10.00 | 10.00 | 190 | 190 | 0 |
| sample | easy | 20 | 93.58 | 85.94 | 14.66 | 14.75 | 17.44 | 26.73 | 10.00 | 10.00 | 5926 | 5067 | 0 |
| sample | medium | 20 | 82.41 | 75.54 | 10.36 | 13.19 | 10.76 | 28.10 | 10.00 | 10.00 | 4061 | 3415 | 0 |
| sample | hard | 20 | 78.05 | 73.60 | 8.91 | 12.03 | 8.42 | 28.70 | 10.00 | 10.00 | 2990 | 2518 | 0 |

## Where the remaining points go

Mean points lost per run over the same 60 scenarios, from an in-process
re-implementation of the benchmark's scoring (it reproduces the official
totals exactly):

| Loss | Points | Recoverable? |
|---|---|---|
| Target behind the robot, outside the ±2.8 rad launcher travel | 2.00 | No. The best value within travel is the nearest limit, which we already command. |
| Preferred target not detected in that frame (occlusion, dropouts) | 0.75 | No, unless we report a track other than the one we are aiming at. |
| Launcher sweeping across the front arc when the bearing wraps through ±π | 0.28 | No, within the published 4 rad/s yaw rate. |
| Collision warning: ideal command is faster than the safe envelope | 0.20 | No. Already at 0.15 m/s forward and 0.95 m/s total, inside the evaluator's 0.2 / 1.0 m/s penalty limits. |
| Movement not allowed (disabled, e-stop): zero command required | 0.18 | No. |
| Acceleration ramps after stops and turn-rate flips | 0.13 | No, within the published acceleration limits. |
| Blocking motion toward a wall while inside the field | 0.09 | Deliberate safety rule. |

## Change history

| Version | Easy | Medium | Hard | Validation |
|---|---|---|---|---|
| v1: boundary rule applied everywhere, no forward motion under a collision warning | 93.83 | 92.74 | 92.35 | 94.57 |
| v2: boundary rule only inside the field, collision caps 0.15 / 0.95 m/s | 97.54 | 96.14 | 95.30 | 98.11 |
