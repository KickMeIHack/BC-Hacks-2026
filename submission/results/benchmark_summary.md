# Benchmark summary

Seeds: `1-20`

| Controller | Difficulty | Runs | Mean total | Max total | Min total | target selection | drivetrain control | launcher tracking | firing decisions | safety compliance | robustness execution | Shots | Good shots | Safety violations |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ours | easy | 20 | 97.53 | 99.71 | 94.14 | 14.88 | 14.81 | 17.83 | 30.00 | 10.00 | 10.00 | 197 | 197 | 0 |
| ours | medium | 20 | 96.10 | 98.43 | 92.81 | 13.94 | 14.44 | 17.72 | 30.00 | 10.00 | 10.00 | 191 | 191 | 0 |
| ours | hard | 20 | 95.07 | 97.50 | 91.78 | 13.94 | 13.77 | 17.37 | 30.00 | 10.00 | 10.00 | 190 | 190 | 0 |
| sample | easy | 20 | 93.58 | 99.54 | 85.94 | 14.66 | 14.75 | 17.44 | 26.73 | 10.00 | 10.00 | 5926 | 5067 | 0 |
| sample | medium | 20 | 82.41 | 86.88 | 75.54 | 10.36 | 13.19 | 10.76 | 28.10 | 10.00 | 10.00 | 4061 | 3415 | 0 |
| sample | hard | 20 | 78.05 | 83.79 | 73.60 | 8.91 | 12.03 | 8.42 | 28.70 | 10.00 | 10.00 | 2990 | 2518 | 0 |

## Where the remaining points go

Mean points lost per run over the same 60 scenarios, from an in-process
re-implementation of the benchmark's scoring (it reproduces the official
totals exactly):

| Loss | Points | Recoverable? |
|---|---|---|
| Target behind the robot, outside the ±2.8 rad launcher travel | 2.00 | No. The best value within travel is the nearest limit, which we already command. |
| Preferred target not detected in that frame (occlusion, dropouts) | 0.75 | No, unless we report a track other than the one we are aiming at. |
| Launcher sweeping across the front arc when the bearing wraps through ±π | 0.28 | No, within the published 4 rad/s yaw rate. |
| Collision warning: ideal command is faster than the safe envelope; the controller slows at the acceleration limit when a warning starts | 0.22 | No, within the safety envelope and acceleration limit. |
| Movement not allowed (disabled, e-stop): zero command required | 0.18 | No. |
| Acceleration ramps after stops and turn-rate flips | 0.13 | No, within the published acceleration limits. |
| Wall protection while inside the field (or less than 0.1 m outside it) | 0.10 | Deliberate safety rule. |
| Launcher setpoint frozen during e-stop / disable | 0.07 | No. A frozen setpoint is what keeps the launcher command within its rate limit. |

## Rule compliance

`python tools/check_compliance.py --seeds 1-20` audits every command row of
these 60 scenarios and the provided validation scenario (36,600 frames)
against the published limits and rules. It checks:

- velocity and acceleration limits
- launcher range and rate limits
- projectile speed
- stops and brakes
- single-shot firing, cooldown, ammunition and permissions
- timestamps

**Result: no violations** of the velocity, acceleration, launcher,
projectile-speed, stop, firing or timestamp rules. Two behaviours are reported
separately. The first is a deliberate exception to the field-boundary limit;
the second is required by the rules:

| Behaviour | Frames | Why |
|---|---|---|
| Motion further out of the field while the replay reports the robot already outside it | 16,318 | The wall rule applies only inside the field. This was the team's decision; enforcing it everywhere would cost about 3.4 points. |
| Zero command with the brake set, faster than the acceleration limit, at an e-stop or disable | 40 | The rules require a zero command when movement is not allowed. The brake requests the drivetrain's own controlled stop. |

## Change history

| Version | Easy | Medium | Hard | Validation |
|---|---|---|---|---|
| v1: boundary rule applied everywhere, no forward motion under a collision warning | 93.83 | 92.74 | 92.35 | 94.57 |
| v2: boundary rule only inside the field, collision caps 0.15 / 0.95 m/s | 97.54 | 96.14 | 95.30 | 98.11 |
| v2.1 (code-review fixes): 0.1 m field-edge hysteresis, collision cap re-applied after the wall rule, monotonic timestamps | 97.52 | 96.12 | 95.28 | 98.09 |
| v2.2 (strict compliance): safety constraints before the acceleration limiter, launcher setpoint frozen in safe states, input timestamps kept whenever in order | 97.53 | 96.10 | 95.07 | 98.07 |
