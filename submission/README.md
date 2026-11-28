# Autonomous Targeting and Control Policy: Heat Robotics Challenge submission

An offline, frame-by-frame controller. For each row of `observations.csv` it
selects and tracks an armor plate and writes exactly one row of `commands.csv`:
drivetrain, launcher yaw/pitch, projectile speed, fire and cancel-fire.

* **Language:** Python 3.9 or later, standard library only (no `pip install` needed)
* **Entry point:** [`controller.py`](controller.py)
* **Algorithm description:** [`docs/ALGORITHM.md`](docs/ALGORITHM.md)
* **Validation output:** [`results/commands.csv`](results/commands.csv), generated from the provided
  validation scenario (`practice_42_medium`)

## Results

Scores from the organisers' `benchmark.py`:

| Run | Total | Target sel. | Drivetrain | Launcher | Firing | Safety | Robustness | Shots (good) |
|---|---|---|---|---|---|---|---|---|
| Provided validation scenario (seed 42, medium) | **98.11** | 13.85 | 14.45 | 19.81 | 30.00 | 10.00 | 10.00 | 20 (20) |
| Provided `sample_controller.py`, same scenario | 82.05 | 10.10 | 11.70 | 10.26 | 30.00 | 10.00 | 10.00 | 182 (182) |

Means over 20 generated seeds per difficulty (`results/benchmark_summary.md`):

| Difficulty | Ours | Sample controller | Our shots, all good | Safety violations |
|---|---|---|---|---|
| easy | 97.54 | 93.58 | 197 / 197 | 0 |
| medium | 96.14 | 82.41 | 191 / 191 | 0 |
| hard | 95.30 | 78.05 | 190 / 190 | 0 |

The sample controller requests 3,000 to 6,000 shots per 20 scenarios against a
20-round magazine. Ours never exceeds the ammunition or the cooldown.

Almost all of the remaining ~3.7 points cannot be recovered within the
published limits: a target behind the launcher's yaw travel, frames where the
preferred target is not detected, and mandatory stops. See the breakdown in
[`results/benchmark_summary.md`](results/benchmark_summary.md).

> **Field boundaries.** While the robot is inside the field, the controller
> blocks any motion toward a wall closer than 0.6 m. In the generated replays
> the robot's own trajectory often leaves the field, reaching −4 m boundary
> distance, as do the targets. Once the robot is reported outside, it cannot
> be against the configured walls, so the normal targeting policy is
> followed. Applying the rule outside the field as well (v1) cost about 3.5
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
python tools/run_suite.py --seeds 1-20 --compare-sample --out results/benchmark_summary.md
```

### Run the tests

```bash
python -m unittest discover -s tests -v
```

The 26 tests cover:
- e-stop, disabled and collision behaviour, plus field boundaries inside
  and outside the field
- launcher dead-zone parking and the optional ballistic aim model
- the safe-stop row written when a frame raises an internal error
- velocity, acceleration and launcher-rate limits under 1,500 rows of random,
  corrupted input
- single rising-edge fire, cooldown and ammunition, including a counter that
  never decrements
- no firing on stale, misaligned or occluded targets
- track-ID changes, false detections and armor misclassification
- causality: output is identical whether or not later rows exist
- missing columns, multiple scenarios in one file, and the command-line interface

The controller is deterministic: the same input always gives byte-identical
output. It is also independent of the CSV column order. Mean processing time is
about 0.15 ms per frame (maximum under 2 ms).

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
tools/run_suite.py         multi-seed benchmark runner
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
* **Missing safety fields** are read as the unsafe case. For example, a
  missing `emergency_stop` value counts as an active e-stop.
* **Ammunition** is tracked both from `ammo_remaining` and from our own shot
  count, and the lower of the two is used. This holds even if the observed
  counter never decrements, as in the practice generator.
* **Rate limits.** Launcher setpoints are slew-limited to the published yaw
  and pitch rates. Drivetrain commands are limited to the published
  acceleration, except when a safety rule (e-stop, disable, collision warning,
  boundary) demands an immediate stop or restriction.
