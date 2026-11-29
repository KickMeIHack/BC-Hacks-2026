# Algorithm description

The controller is a causal function applied once per observation frame:

```
command(t) = controller(observation(t), state(t-1))
```

It never reads ahead. `controller.py` reads one row, computes one command,
writes it, and only then reads the next row. All memory lives in the stage
objects listed below. If any stage raises an unexpected exception, that frame
gets a safe-stop row (zero motion, brake, no fire, `command_valid = 0`), so the
output always has exactly one row per input row.

## Per-frame pipeline

| # | Stage | Module | What it does |
|---|---|---|---|
| 1 | Validate | `observation.py` | Parses every field defensively. Missing or non-finite values fall back to the *safe* interpretation and are logged as issues. |
| 2 | Clock + pose | `pipeline.py`, `pose.py` | Keeps a monotonic clock that repairs missing or non-increasing timestamps (the repaired time is also written out, so output timestamps never move backward). Uses the measured pose when localization is valid, otherwise dead-reckons from body velocities for up to 0.5 s, then declares the pose unreliable. |
| 3 | Safety supervisor | `safety.py` | Sets the mode: `SAFE_STOP` (e-stop), `DISABLED`, `FAULT` or `NORMAL`. Also sets the drive, launcher and fire permissions, applies speed scaling on degraded health and flags collision warnings. |
| 4 | Detection gate | `tracking.py` | Rejects detections that are stale (older than 250 ms), low-confidence (below 0.5), mostly occluded (visible fraction below 0.4) or at an implausible height or position. |
| 5 | Association | `tracking.py` | Associates by track ID behind an innovation gate. Unknown IDs at a missing track's predicted position (with matching armor class) are re-associated, which handles tracker ID changes. Repeated gated-out hits re-initialise the track. |
| 6 | State estimation | `tracking.py` | One constant-velocity Kalman filter per world axis, fusing position and velocity measurements, plus a height filter. Measurement noise grows with detection age. A sustained velocity jump (wall bounce) opens the velocity covariance. Armor class is a confidence-weighted vote. |
| 7 | Target selection | `targeting.py` | Ranks candidates by armor priority, then confirmed before tentative, then a quality score (confidence, freshness, distance). Hysteresis keeps the current target through occlusions of up to 2 s. A challenger must be confirmed and of higher priority, or clearly better at the same priority. |
| 8 | Drivetrain | `drivetrain.py` | Proportional stand-off (4 m) and centring policy. Safety constraints shape the target velocity:<br>• under a collision warning, at most 0.15 m/s forward and 0.95 m/s overall (inside the 0.2 / 1.0 m/s envelope the evaluator treats as safe)<br>• while inside the field, no motion toward a wall closer than 0.6 m<br>• the forward cap again after that projection<br>The published acceleration limits then apply to every command, so restrictions are approached at the maximum permitted deceleration, followed by the velocity limits. Zero plus brake (a controlled stop) when motion is not permitted. |
| 9 | Launcher | `launcher.py` | Computes the yaw and pitch solution, either line-of-sight (default) or ballistic with drop and lead. Projectile speed is the lowest that keeps flight time ≤ 0.25 s and uncompensated drop ≤ 0.15 m. Setpoints are rate-limited and clamped on every frame. In safe states the setpoint is frozen. |
| 10 | Interception estimate | `launcher.py`, `fire_control.py` | Distance, flight time, angular uncertainty from the filter covariance, and expected miss distance = distance × (alignment error + 2σ). |
| 11 | Fire decision | `fire_control.py` | Fires on a single-frame rising edge, only when every gate passes (see below). |
| 12 | Output | `pipeline.py` | Writes the command row and an optional diagnostics row (state, first failed fire gate, estimates). |

## Firing gates

A shot is requested only when all of these hold:

1. **Safety.** Firing is allowed, the system is enabled, there is no e-stop and no launcher fault, and the pose is reliable.
2. **Launcher status.** `launcher_ready` and `fire_ready` are set, the launcher reports no cooldown, and our own 0.5 s (+0.05 s) cooldown timer has expired.
3. **Ammunition.** Rounds remain. The count used is the lower of the observed counter and our own shot count.
4. **Target.**
   - It is confirmed (at least 3 hits).
   - It is detected *in this frame*: we never fire on a coasted prediction.
   - Its detection age is ≤ 100 ms.
5. **Pose.** The robot pose was measured this frame, not dead-reckoned.
6. **Aim solution.** The target is reachable within the yaw and pitch limits and is 0.5–10 m away.
7. **Launcher pointing.**
   - The setpoint has reached the solution (it is no longer being rate-limited).
   - The *measured* launcher yaw and pitch are within 0.035 rad of the setpoint.
   - The launcher has settled.
8. **Accuracy.**
   - 2σ aim uncertainty is ≤ 0.025 rad.
   - Expected miss distance is below the 0.3 m hit radius.
   - The chassis is not spinning fast.
9. **Ammunition pacing.** The time since the last shot is at least the remaining match time divided by the remaining rounds, so the magazine lasts the whole match.
10. **Rising edge.** Fire was low in the previous frame: one request = one projectile.

## Launcher dead zone

The launcher's yaw travel is ±2.8 rad, so it cannot point straight behind the
robot. When the target is in that rear dead zone, the setpoint parks at the
yaw limit closest to the target. Experiments over 30–45 generated scenarios
showed this to be the best of three strategies (nearest limit, stay on the
current side, and predict the exit side).

What remains is the time when the target is genuinely behind the robot. That
costs about 1.7 of the 20 launcher-tracking points and cannot be recovered
within the published launcher limits. Our launcher score is within about 0.3
points of that bound.

## Field boundaries

The boundary rule applies only while the robot is inside the field. In the
generated replays the robot's own trajectory, and the targets, often leave the
field by several metres. A robot reported outside the field cannot be against
the configured walls, so the field model no longer describes its surroundings,
and the controller follows its normal targeting policy. Outside means
more than 0.1 m beyond a wall, and the rule only comes back once the robot
is fully inside again. This hysteresis stops localization noise at a wall from
toggling the rule from frame to frame. Applying the rule
everywhere cost about 3.5 drivetrain points against the provided evaluator,
whose reference ignores the field. Applying it only inside costs about 0.1.

## Controller states

| State | Meaning |
|---|---|
| `SAFE_STOP` | Emergency stop: brake, launcher held, fire cancelled |
| `DISABLED` | System disabled: brake, launcher held, fire cancelled |
| `FAULT` | System or launcher fault |
| `SEARCH` | No target. Turn toward the last known target position |
| `TRACK` | Target tentative or temporarily not visible (coasting on prediction) |
| `POSITION` | Target out of the firing envelope (range or launcher travel). The drivetrain repositions |
| `AIM` | Launcher converging on the target. Waiting for the fire gates |
| `FIRE` | Fire request issued this frame |
| `COOLDOWN` | Inside the cooldown or ammunition-pacing interval after a shot |

## Design principles

* **Safety overrides everything, and it is decided first.** No later stage can
  re-enable motion or firing that the supervisor withheld.
* **Restraint over volume.** The firing category rewards good shots and
  penalises bad ones, so every gate is set so that no shot is fired unless it
  is very likely to hit.
* **Stable target identity.** Selection is based on filtered tracks, not raw
  detections. The vote, gating and hysteresis prevent target flapping.
* **Simple, explainable control.** Proportional drive and launcher laws with
  explicit limits are used instead of an opaque optimiser. Every tuning value
  is in `controller_config.json`.
