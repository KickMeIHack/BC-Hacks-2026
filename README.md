# Autonomous Targeting and Control Policy: Heat Robotics Challenge submission

An offline, frame-by-frame controller. For each row of `observations.csv` it
selects and tracks an armor plate and writes exactly one row of `commands.csv`:
drivetrain, launcher yaw/pitch, projectile speed, fire and cancel-fire.

* **Language:** Python 3.9 or later, standard library only (no `pip install` needed)
* **Entry point:** [`controller.py`](controller.py)
* **Algorithm description:** [`docs/ALGORITHM.md`](docs/ALGORITHM.md)
* **Validation output:** [`results/commands.csv`](results/commands.csv), generated from the provided
  validation scenario (`practice_42_medium`)

## Interactive Animation

A scripted 2D visual demonstration created by The Protomen for BC Hacks 2026.

To run the animation locally, open `animation/index.html` in your browser.

On Windows:

```cmd
start animation\index.html
```

No additional dependencies or installation are required.

For more information, see the [Animation README](animation/README.md).

## Results

Scores from the organisers' `benchmark.py`:

| Run | Total | Target sel. | Drivetrain | Launcher | Firing | Safety | Robustness | Shots (good) |
|---|---|---|---|---|---|---|---|---|
| Provided validation scenario (seed 42, medium) | **98.07** | 13.85 | 14.41 | 19.81 | 30.00 | 10.00 | 10.00 | 20 (20) |
| Provided `sample_controller.py`, same scenario | 82.05 | 10.10 | 11.70 | 10.26 | 30.00 | 10.00 | 10.00 | 182 (182) |

Means over 20 generated seeds per difficulty (`results/benchmark_summary.md`):

| Difficulty | Ours (mean) | Ours (max / min) | Sample controller (mean) | Our shots, all good | Safety violations |
|---|---|---|---|---|---|
| easy | 97.53 | 99.71 / 94.14 | 93.58 | 197 / 197 | 0 |
| medium | 96.10 | 98.43 / 92.81 | 82.41 | 191 / 191 | 0 |
| hard | 95.07 | 97.50 / 91.78 | 78.05 | 190 / 190 | 0 |

The sample controller requests 3,000 to 6,000 shots per 20 scenarios against a
20-round magazine. Ours never exceeds the ammunition or the cooldown.

Almost all of the remaining ~3.7 points cannot be recovered within the
published limits: a target behind the launcher's yaw travel, frames where the
preferred target is not detected, and mandatory stops. See the breakdown in
[`results/benchmark_summary.md`](results/benchmark_summary.md).

> **Field boundaries.** While the robot is inside the field, the controller
> blocks any motion toward a wall closer than 0.6 m. In the generated replays
> the robot's own trajectory often leaves the field, reaching −4 m boundary
> distance, as do the targets. Once the robot is reported clearly outside
> (more than 0.1 m beyond a wall), it cannot be against the configured walls,
> so the normal targeting policy is followed. The switch has hysteresis, so
> pose noise at a wall cannot toggle it. Applying the rule outside the field as well (v1) cost about 3.5
> drivetrain points against the provided evaluator, whose reference ignores
> the field.

## Running

All commands are run from this `submission` folder. The organisers' package is
assumed to be next to it in `../autonomous_control_benchmark`.

### Run the controller directly

```bash
python controller.py observations.csv commands.csv interface_config.json
```

| Argument | Meaning |
|---|---|
| `observations.csv` | input observation stream |
| `commands.csv` | output file (one row per observation row) |
| `interface_config.json` | published limits (drivetrain, launcher, field, timing) |
| `--params FILE` | optional tuning file (default: [`controller_config.json`](controller_config.json)) |
| `--log FILE` | optional per-frame diagnostics CSV (state, fire-gate reason, estimates) |

### Reproduce the validation result

```bash
cd ../autonomous_control_benchmark
python benchmark.py run -- python ../submission/controller.py {observations} {commands} {config}
python benchmark.py evaluate
```

### Reproduce the multi-seed summary

```bash
python tools/run_suite.py --seeds 1-20 --out results/benchmark_summary.md
```

### Live dashboard

Running the benchmark opens the dashboard automatically:

```bash
python tools/run_suite.py --seeds 1-20 --out results/benchmark_summary.md
```

1. `run_suite.py` starts the dashboard server in the background, unless one
   is already running.
2. It opens http://127.0.0.1:8000 in a new browser tab.
3. It writes each finished run to `results/live/` as soon as the run completes.
4. The page checks those files every 1.5 seconds and redraws, so its scores
   and charts fill in while the benchmark is still running.

A status light shows "Benchmark running · N of M runs" (amber), "Up to date"
(green) or "Benchmark stopped early" (red). The server keeps running after the
benchmark finishes, so the tab always shows the last run.

- **Run from any folder.** Relative paths such as `--out` are resolved from
  the `submission` folder.
- **Stop the server:** `python tools/dashboard.py --stop`.
- **Skip the dashboard:** add `--no-dashboard` to `run_suite.py`.
- **Start it by hand:** `python tools/dashboard.py`. Add `--host 0.0.0.0` to
  view it from another device on the same network.

It uses the standard library only and works offline. If port 8000 is taken,
the next free port up to 8009 is used.

### Audit rule compliance

```bash
python tools/check_compliance.py --seeds 1-20
```

This checks every command row of 60 generated scenarios and the validation
scenario against the published limits and rules:
- velocity, acceleration, launcher range and rate limits, projectile speed
- stops and brakes
- single-shot firing, cooldown, ammunition and permissions
- timestamps

The result is no violations of the velocity, acceleration, launcher,
projectile-speed, stop, firing or timestamp rules. Two behaviours are reported
separately:
- **The inside-only wall rule (see Field boundaries above).** This is a
  deliberate exception. While the replay reports the robot outside the field,
  the controller does not apply the field-boundary limit.
- **The zero-plus-brake stop.** The rules require it when movement is not
  allowed.

### Run the tests

```bash
python -m unittest discover -s tests -v
```

The 39 tests cover:
- e-stop, disabled and collision behaviour, plus field boundaries inside
  and outside the field
- acceleration and launcher-rate limits holding through collision-warning
  onset, wall-margin entry and e-stops
- launcher dead-zone parking and the optional ballistic aim model
- the safe-stop row written when a frame raises an internal error, including
  rate limits on the frame after it
- monotonic output timestamps and logging of repaired fields
- velocity, acceleration and launcher-rate limits under 1,500 rows of random,
  corrupted input
- single rising-edge fire, cooldown and ammunition, including a counter that
  never decrements
- no firing on stale, misaligned or occluded targets
- track-ID changes, false detections and armor misclassification
- causality: output is identical whether or not later rows exist
- missing columns, multiple scenarios in one file, and the command-line interface,
  including a missing input file
- the CSV value parsers, and identical commands with diagnostics on or off

The controller is deterministic: the same input always gives byte-identical
output. It is also independent of the CSV column order. Mean processing time is
about 0.1 ms per frame (maximum under 2 ms).

## Files

```
controller.py              entry point (CLI)
controller_config.json     tuning parameters (every key optional)
requirements.txt           no third-party dependencies
heat_controller/
  observation.py           parse + validate a row; conservative defaults
  pose.py                  robot pose (measured, or dead-reckoned on dropouts)
  safety.py                safety supervisor: e-stop, disabled, faults, localization
  tracking.py              Kalman-filter tracker, gating, ID-change re-association
  targeting.py             priority + hysteresis target selection
  drivetrain.py            stand-off / centring policy + acceleration, collision, boundary limits
  launcher.py              aim solution, projectile speed, rate limits, dead-zone handling
  fire_control.py          firing gates, cooldown, ammunition pacing
  pipeline.py              wires the stages together, one frame at a time
  geometry.py, config.py   helpers and configuration loading
tests/test_controller.py   unit / property tests
tools/run_suite.py         multi-seed benchmark runner (also feeds the live dashboard)
tools/dashboard.py         live benchmark dashboard server (page in tools/dashboard/)
tools/check_compliance.py  rule-compliance audit over generated scenarios
docs/ALGORITHM.md          algorithm description
results/                   validation commands.csv, report, diagnostics, summaries
```

## Configuration switches worth knowing

| Key in `controller_config.json` | Default | Effect |
|---|---|---|
| `launcher.aim_model` | `line_of_sight` | `ballistic` adds gravity-drop and target-motion lead compensation |
| `drivetrain.boundary_margin_m` | `0.6` | distance at which motion toward a wall is blocked (inside the field) |
| `drivetrain.collision_max_forward_mps`, `collision_max_speed_mps` | `0.15`, `0.95` | speed caps during a collision warning |
| `targeting.armor_priority` | `[1, 2, …, 8]` | armor classes in priority order |
| `fire_control.ammo_pacing` | `true` | spreads ammunition over the remaining match time |
| `fire_control.max_engagement_range_m` | `10.0` | no shots beyond this range |

## Assumptions

* **Aim convention.** The published reference launcher command is the
  line-of-sight angle (`ideal_pitch = atan2(z, horizontal distance)`), so the
  default aim model points at the target and assumes the launcher applies drop
  compensation for the commanded speed. A full ballistic solver is included
  (`aim_model: ballistic`).
* **Timestamps** are copied from the input. A missing or non-increasing
  timestamp is replaced by the previous one plus the nominal period, so the
  command file never moves backward in time, and the repair is logged.
* **Missing safety fields** are read as the unsafe case. For example, a
  missing `emergency_stop` value counts as an active e-stop.
* **Ammunition** is tracked both from `ammo_remaining` and from our own shot
  count, and the lower of the two is used. This holds even if the observed
  counter never decrements, as in the practice generator.
* **Rate limits.** Launcher setpoints are slew-limited to the published yaw
  and pitch rates on every frame. In safe states the setpoint is frozen rather
  than moved. Drivetrain commands always respect the published acceleration
  limits: collision-warning and wall restrictions are approached at the
  maximum permitted deceleration. The one exception is a required stop (e-stop,
  disable, movement not allowed). There the command is zero with the brake
  set, which requests the drivetrain's own controlled stop.
