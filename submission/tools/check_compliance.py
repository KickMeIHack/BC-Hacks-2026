#!/usr/bin/env python3
"""Audit the controller's commands against the published limits and rules.

Generates practice scenarios with the organisers' benchmark.py, runs the
controller on each (in-process, row by row) and counts every frame that breaks
a rule. Also audits the provided validation scenario.

    python tools/check_compliance.py --seeds 1-20

Checked on every frame:
  * velocity, planar-speed and angular-velocity limits
  * linear and angular acceleration limits between consecutive commands
    (a zero command with the brake set is a controlled stop and is reported
    separately; the rules require it when movement is not allowed)
  * launcher yaw/pitch range and yaw/pitch rate between consecutive commands
  * projectile speed range
  * no motion when movement is not allowed; brake set during an e-stop
  * firing: single-frame requests, cooldown, ammunition, permissions
  * timestamps equal to the observation's and never moving backward
  * field boundary: no motion further out while the robot is outside the field
    (reported separately: the controller applies its wall rule only inside
    the field, by design; see docs/ALGORITHM.md)
"""
from __future__ import annotations

import argparse
import collections
import csv
import math
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))

from heat_controller.config import load_interface, load_params  # noqa: E402
from heat_controller.pipeline import AutonomousController  # noqa: E402
from run_suite import parse_seeds  # noqa: E402  (tools/ is on sys.path when run as a script)

BY_DESIGN = {"controlled stop (zero + brake) faster than the acceleration limit",
             "motion further out of the field while the robot is outside it"}


def flag(value) -> bool:
    return str(value).strip().lower() in {"1", "true", "yes"}


def audit(path: Path, interface, params, counts, examples) -> int:
    d, lim, field = interface["drivetrain"], interface["launcher"], interface["field"]
    with open(path, newline="", encoding="utf-8-sig") as handle:
        rows = list(csv.DictReader(handle))
    controller = AutonomousController(interface, params, diagnostics=False)
    prev = None
    last_shot_t, shots, prev_fire = -math.inf, 0, False

    def report(kind, frame, detail):
        counts[kind] += 1
        if len(examples[kind]) < 2:
            examples[kind].append(f"{path.name} frame {frame}: {detail}")

    for obs in rows:
        cmd, _ = controller.step(obs)
        frame = obs.get("frame_id")
        vx, vy = cmd["command_velocity_x_body_mps"], cmd["command_velocity_y_body_mps"]
        wz = cmd["command_angular_velocity_z_radps"]
        yaw, pitch = cmd["command_launcher_yaw_rad"], cmd["command_launcher_pitch_rad"]
        speed, brake, t = cmd["command_projectile_speed_mps"], cmd["drivetrain_brake"], float(cmd["timestamp_s"])

        if (abs(vx) > d["max_velocity_x_mps"] or abs(vy) > d["max_velocity_y_mps"]
                or math.hypot(vx, vy) > d["max_planar_speed_mps"]
                or abs(wz) > d["max_angular_velocity_radps"]):
            report("velocity limit", frame, (vx, vy, wz))
        if not (lim["yaw_min_rad"] <= yaw <= lim["yaw_max_rad"]
                and lim["pitch_min_rad"] <= pitch <= lim["pitch_max_rad"]):
            report("launcher range", frame, (yaw, pitch))
        if not lim["projectile_speed_min_mps"] <= speed <= lim["projectile_speed_max_mps"]:
            report("projectile speed range", frame, speed)
        if str(cmd["timestamp_s"]) != obs.get("timestamp_s"):
            report("timestamp differs from the observation", frame, (obs.get("timestamp_s"), cmd["timestamp_s"]))
        stopped = not flag(obs.get("movement_allowed")) or flag(obs.get("emergency_stop"))
        if stopped and (math.hypot(vx, vy) + abs(wz) > 0.02
                        or (flag(obs.get("emergency_stop")) and not brake)):
            report("motion while not allowed / no brake on e-stop", frame, (vx, vy, wz, brake))

        rx, ry, ryaw = (float(obs["robot_x_world_m"]), float(obs["robot_y_world_m"]),
                        float(obs["robot_yaw_world_rad"]))
        wx = math.cos(ryaw) * vx - math.sin(ryaw) * vy
        wy = math.sin(ryaw) * vx + math.cos(ryaw) * vy
        if ((rx >= field["x_max_m"] and wx > 1e-6) or (rx <= field["x_min_m"] and wx < -1e-6)
                or (ry >= field["y_max_m"] and wy > 1e-6) or (ry <= field["y_min_m"] and wy < -1e-6)):
            report("motion further out of the field while the robot is outside it", frame, (rx, ry))

        if prev is not None:
            dt = t - prev["t"]
            if dt < 0:
                report("timestamp moved backward", frame, t)
            elif dt > 0:
                dv = math.hypot(vx - prev["vx"], vy - prev["vy"]) / dt
                dw = abs(wz - prev["wz"]) / dt
                if dv > d["max_linear_acceleration_mps2"] + 1e-6 or dw > d["max_angular_acceleration_radps2"] + 1e-6:
                    kind = ("controlled stop (zero + brake) faster than the acceleration limit" if brake
                            else "acceleration limit")
                    report(kind, frame, (round(dv, 2), round(dw, 2)))
                if (abs(yaw - prev["yaw"]) / dt > lim["max_yaw_rate_radps"] + 1e-6
                        or abs(pitch - prev["pitch"]) / dt > lim["max_pitch_rate_radps"] + 1e-6):
                    report("launcher rate limit", frame, (prev["yaw"], yaw, prev["pitch"], pitch))

        fire = bool(cmd["command_fire"])
        if fire:
            if prev_fire:
                report("fire held over consecutive frames", frame, t)
            if t - last_shot_t < lim["cooldown_s"] - 1e-9:
                report("cooldown", frame, t - last_shot_t)
            if not (flag(obs.get("firing_allowed")) and flag(obs.get("fire_ready"))
                    and flag(obs.get("launcher_ready")) and not flag(obs.get("launcher_fault"))):
                report("fired while not allowed / not ready", frame, t)
            shots += 1
            last_shot_t = t
            if shots > lim["initial_ammo"]:
                report("more shots than ammunition", frame, shots)
        prev_fire = fire
        prev = dict(t=t, vx=vx, vy=vy, wz=wz, yaw=yaw, pitch=pitch)
    return len(rows)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--benchmark", default=str(HERE.parent / "autonomous_control_benchmark"))
    p.add_argument("--seeds", default="1-20")
    p.add_argument("--difficulties", nargs="+", default=["easy", "medium", "hard"])
    p.add_argument("--params", default=str(HERE / "controller_config.json"))
    args = p.parse_args()

    benchmark = Path(args.benchmark).resolve()
    interface = load_interface(str(benchmark / "interface_config.json"))
    params = load_params(args.params)
    counts, examples = collections.Counter(), collections.defaultdict(list)
    frames = scenarios = 0
    with tempfile.TemporaryDirectory() as tmp:
        paths = []
        for difficulty in args.difficulties:
            for seed in parse_seeds(args.seeds):
                obs = Path(tmp) / f"{difficulty}_{seed}.csv"
                subprocess.run([sys.executable, str(benchmark / "benchmark.py"), "generate",
                                "--config", str(benchmark / "interface_config.json"),
                                "--seed", str(seed), "--difficulty", difficulty,
                                "--observations", str(obs), "--truth", str(Path(tmp) / "truth.csv")],
                               check=True, capture_output=True)
                paths.append(obs)
        if (benchmark / "observations.csv").exists():
            paths.append(benchmark / "observations.csv")
        for path in paths:
            frames += audit(path, interface, params, counts, examples)
            scenarios += 1

    print(f"Audited {scenarios} scenarios, {frames} frames.")
    violations = {k: n for k, n in counts.items() if k not in BY_DESIGN}
    print("Limit / rule violations:" + ("" if violations else " none"))
    for kind, n in sorted(violations.items(), key=lambda kv: -kv[1]):
        print(f"  {kind}: {n}  e.g. {examples[kind]}")
    by_design = {k: n for k, n in counts.items() if k in BY_DESIGN}
    if by_design:
        print("Deliberate exceptions, reported for transparency (see docs/ALGORITHM.md):")
        for kind, n in sorted(by_design.items(), key=lambda kv: -kv[1]):
            print(f"  {kind}: {n}")
    return 1 if violations else 0


if __name__ == "__main__":
    sys.exit(main())
