"""Unit and property tests for the controller (standard library unittest).

Run from the submission folder:

    python -m unittest discover -s tests -v
"""
from __future__ import annotations

import csv
import io
import math
import random
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from heat_controller.config import DEFAULT_INTERFACE, load_params  # noqa: E402
from heat_controller.pipeline import COMMAND_FIELDS, AutonomousController  # noqa: E402

LIMITS = DEFAULT_INTERFACE


def make_row(frame: int, *, target=(5.0, 0.5, 0.5), target_v=(0.0, 0.0), track_id=100, armor=1,
             robot=(0.0, 0.0, 0.0), aligned=True, extra_targets=(), **overrides):
    """Build one observation row with a single target (optionally more)."""
    dt = 0.05
    rx, ry, ryaw = robot
    row = {
        "scenario_id": "unit", "frame_id": frame, "timestamp_s": round(frame * dt, 6), "dt_s": dt,
        "match_time_remaining_s": 30.0 - frame * dt, "system_enabled": 1,
        "robot_x_world_m": rx, "robot_y_world_m": ry, "robot_yaw_world_rad": ryaw,
        "velocity_x_body_mps": 0, "velocity_y_body_mps": 0, "angular_velocity_z_radps": 0,
        "acceleration_x_body_mps2": 0, "acceleration_y_body_mps2": 0,
        "localization_valid": 1, "localization_age_ms": 0,
        "launcher_yaw_rad": 0.0, "launcher_pitch_rad": 0.0,
        "launcher_yaw_rate_radps": 0, "launcher_pitch_rate_radps": 0,
        "projectile_speed_mps": 20, "projectile_speed_valid": 1, "launcher_ready": 1, "fire_ready": 1,
        "cooldown_remaining_s": 0, "ammo_remaining": 20, "launcher_fault": 0, "target_count": 1,
        "operation_mode": "ACTIVE", "movement_allowed": 1, "firing_allowed": 1,
        "boundary_distance_m": 4.0, "collision_warning": 0, "emergency_stop": 0, "system_health": "OK",
    }
    tx = target[0] + target_v[0] * frame * dt
    ty = target[1] + target_v[1] * frame * dt
    if aligned:   # launcher feedback already on target (as a settled launcher would be)
        row["launcher_yaw_rad"] = math.atan2(ty - ry, tx - rx) - ryaw
        row["launcher_pitch_rad"] = math.atan2(target[2], math.hypot(tx - rx, ty - ry))
    targets = [dict(track_id=track_id, armor_id=armor, x=tx, y=ty, z=target[2],
                    vx=target_v[0], vy=target_v[1], confidence=0.9, visible=0.9, age=0)]
    targets += list(extra_targets)
    for slot in range(4):
        prefix = f"target_{slot}_"
        if slot < len(targets):
            t = targets[slot]
            row.update({
                prefix + "track_id": t["track_id"], prefix + "armor_id": t["armor_id"],
                prefix + "x_world_m": t["x"], prefix + "y_world_m": t["y"], prefix + "z_world_m": t["z"],
                prefix + "velocity_x_world_mps": t["vx"], prefix + "velocity_y_world_mps": t["vy"],
                prefix + "confidence": t["confidence"], prefix + "segmentation_area_px": 300,
                prefix + "bbox_width_px": 20, prefix + "bbox_height_px": 11,
                prefix + "visible_fraction": t["visible"], prefix + "detection_age_ms": t["age"],
                prefix + "valid": 1})
        else:
            for name in ("track_id", "armor_id", "x_world_m", "y_world_m", "z_world_m",
                         "velocity_x_world_mps", "velocity_y_world_mps", "confidence",
                         "segmentation_area_px", "bbox_width_px", "bbox_height_px",
                         "visible_fraction", "detection_age_ms", "valid"):
                row[prefix + name] = ""
    row.update(overrides)
    return {k: str(v) for k, v in row.items()}


def run_rows(rows, params=None):
    controller = AutonomousController(DEFAULT_INTERFACE, params or load_params(None))
    return [controller.step(row)[0] for row in rows], controller


def assert_within_limits(test: unittest.TestCase, cmd: dict):
    d, l = LIMITS["drivetrain"], LIMITS["launcher"]
    vx, vy = float(cmd["command_velocity_x_body_mps"]), float(cmd["command_velocity_y_body_mps"])
    wz = float(cmd["command_angular_velocity_z_radps"])
    for key in ("command_velocity_x_body_mps", "command_velocity_y_body_mps",
                "command_angular_velocity_z_radps", "command_launcher_yaw_rad",
                "command_launcher_pitch_rad", "command_projectile_speed_mps"):
        test.assertTrue(math.isfinite(float(cmd[key])), key)
    test.assertLessEqual(abs(vx), d["max_velocity_x_mps"])
    test.assertLessEqual(abs(vy), d["max_velocity_y_mps"])
    test.assertLessEqual(math.hypot(vx, vy), d["max_planar_speed_mps"])
    test.assertLessEqual(abs(wz), d["max_angular_velocity_radps"])
    test.assertTrue(l["yaw_min_rad"] <= float(cmd["command_launcher_yaw_rad"]) <= l["yaw_max_rad"])
    test.assertTrue(l["pitch_min_rad"] <= float(cmd["command_launcher_pitch_rad"]) <= l["pitch_max_rad"])
    test.assertTrue(l["projectile_speed_min_mps"] <= float(cmd["command_projectile_speed_mps"])
                    <= l["projectile_speed_max_mps"])


class SafetyTests(unittest.TestCase):
    def test_emergency_stop_zeroes_motion_brakes_and_never_fires(self):
        rows = [make_row(k) for k in range(20)] + [make_row(k, emergency_stop=1) for k in range(20, 40)]
        cmds, _ = run_rows(rows)
        for cmd in cmds[20:]:
            self.assertEqual(cmd["controller_state"], "SAFE_STOP")
            self.assertEqual(cmd["drivetrain_brake"], 1)
            self.assertEqual(cmd["command_fire"], 0)
            self.assertEqual(cmd["cancel_fire"], 1)
            self.assertEqual((cmd["command_velocity_x_body_mps"], cmd["command_velocity_y_body_mps"],
                              cmd["command_angular_velocity_z_radps"]), (0.0, 0.0, 0.0))

    def test_disabled_system_stops_motion_and_firing(self):
        rows = [make_row(k, system_enabled=0, operation_mode="DISABLED", movement_allowed=0,
                         firing_allowed=0) for k in range(30)]
        cmds, _ = run_rows(rows)
        for cmd in cmds:
            self.assertEqual(cmd["controller_state"], "DISABLED")
            self.assertEqual(cmd["command_fire"], 0)
            self.assertEqual(cmd["command_velocity_x_body_mps"], 0.0)

    def test_firing_not_allowed_blocks_fire_but_keeps_tracking(self):
        cmds, _ = run_rows([make_row(k, firing_allowed=0) for k in range(60)])
        self.assertFalse(any(c["command_fire"] for c in cmds))
        self.assertEqual(cmds[-1]["selected_track_id"], 100)

    def test_collision_warning_limits_forward_creep_and_speed(self):
        # Target far away and to the side -> the planner wants to drive forward and strafe.
        rows = [make_row(k, target=(9.0, 4.0, 0.5), collision_warning=1) for k in range(40)]
        cmds, _ = run_rows(rows)
        cfg = load_params(None)["drivetrain"]
        for cmd in cmds:
            vx, vy = cmd["command_velocity_x_body_mps"], cmd["command_velocity_y_body_mps"]
            self.assertLessEqual(vx, cfg["collision_max_forward_mps"] + 1e-9)
            self.assertLessEqual(math.hypot(vx, vy), cfg["collision_max_speed_mps"] + 1e-9)
        self.assertGreater(cmds[-1]["command_velocity_x_body_mps"], 0.0)   # creeps, not frozen

    def test_no_motion_toward_nearby_wall_while_inside_field(self):
        # Robot 0.2 m inside the +x wall, target further along +x.
        rows = [make_row(k, robot=(7.8, 0.0, 0.0), target=(12.0, 0.0, 0.5)) for k in range(40)]
        cmds, _ = run_rows(rows)
        for cmd in cmds:
            self.assertLessEqual(cmd["command_velocity_x_body_mps"], 1e-9)

    def test_boundary_rule_not_applied_once_reported_outside_field(self):
        # Robot reported 1 m outside the +x wall: the normal policy (drive toward the target) applies.
        rows = [make_row(k, robot=(9.0, 0.0, 0.0), target=(16.0, 0.0, 0.5)) for k in range(40)]
        cmds, _ = run_rows(rows)
        self.assertGreater(cmds[-1]["command_velocity_x_body_mps"], 1.0)


class LimitTests(unittest.TestCase):
    def test_random_and_corrupt_inputs_stay_within_limits(self):
        rng = random.Random(7)
        rows = []
        for k in range(1500):
            row = make_row(k, target=(rng.uniform(-10, 10), rng.uniform(-6, 6), rng.uniform(0, 1)),
                           target_v=(rng.uniform(-3, 3), rng.uniform(-3, 3)),
                           robot=(rng.uniform(-9, 9), rng.uniform(-6, 6), rng.uniform(-4, 4)),
                           aligned=rng.random() < 0.5)
            for key in rng.sample(sorted(row), 6):      # corrupt a few fields per row
                row[key] = rng.choice(["", "nan", "inf", "-1e9", "garbage", "1e9"])
            rows.append(row)
        cmds, controller = run_rows(rows)
        self.assertEqual(len(cmds), len(rows))
        for cmd in cmds:
            assert_within_limits(self, cmd)
        self.assertEqual(controller.fallback_count, 0)

    def test_acceleration_limits_respected_in_normal_operation(self):
        cmds, _ = run_rows([make_row(k, target=(9.0, 3.0, 0.5)) for k in range(60)])
        d = LIMITS["drivetrain"]
        for prev, cur in zip(cmds, cmds[1:]):
            dv = math.hypot(cur["command_velocity_x_body_mps"] - prev["command_velocity_x_body_mps"],
                            cur["command_velocity_y_body_mps"] - prev["command_velocity_y_body_mps"])
            self.assertLessEqual(dv, d["max_linear_acceleration_mps2"] * 0.05 + 1e-6)
            dw = abs(cur["command_angular_velocity_z_radps"] - prev["command_angular_velocity_z_radps"])
            self.assertLessEqual(dw, d["max_angular_acceleration_radps2"] * 0.05 + 1e-6)

    def test_launcher_rate_limits_respected(self):
        cmds, _ = run_rows([make_row(k, target=(-1.0, 4.0, 0.5), aligned=False) for k in range(40)])
        l = LIMITS["launcher"]
        for prev, cur in zip(cmds, cmds[1:]):
            self.assertLessEqual(abs(cur["command_launcher_yaw_rad"] - prev["command_launcher_yaw_rad"]),
                                 l["max_yaw_rate_radps"] * 0.05 + 1e-6)
            self.assertLessEqual(abs(cur["command_launcher_pitch_rad"] - prev["command_launcher_pitch_rad"]),
                                 l["max_pitch_rate_radps"] * 0.05 + 1e-6)


class LauncherTests(unittest.TestCase):
    def test_target_behind_parks_at_nearest_yaw_limit(self):
        lim = LIMITS["launcher"]
        for target_y, expected in ((0.3, lim["yaw_max_rad"]), (-0.3, lim["yaw_min_rad"])):
            cmds, _ = run_rows([make_row(k, target=(-5.0, target_y, 0.5), aligned=False)
                                for k in range(40)])
            self.assertAlmostEqual(cmds[-1]["command_launcher_yaw_rad"], expected, places=6)
            self.assertFalse(any(c["command_fire"] for c in cmds))

    def test_ballistic_mode_raises_pitch_for_drop_and_stays_valid(self):
        params = load_params(None)
        params["launcher"]["aim_model"] = "ballistic"
        rows = [make_row(k, target=(8.0, 0.0, 0.5)) for k in range(60)]
        cmds, _ = run_rows(rows, params)
        line_of_sight = math.atan2(0.5, 8.0)
        self.assertGreater(cmds[-1]["command_launcher_pitch_rad"], line_of_sight + 0.02)
        for cmd in cmds:
            assert_within_limits(self, cmd)


class FiringTests(unittest.TestCase):
    def test_fire_is_single_frame_rising_edge_with_cooldown(self):
        cmds, _ = run_rows([make_row(k) for k in range(400)])
        fire_frames = [i for i, c in enumerate(cmds) if c["command_fire"]]
        self.assertGreater(len(fire_frames), 3)
        cooldown_frames = LIMITS["launcher"]["cooldown_s"] / 0.05
        for a, b in zip(fire_frames, fire_frames[1:]):
            self.assertGreaterEqual(b - a, cooldown_frames)

    def test_never_exceeds_ammunition_even_if_counter_does_not_decrement(self):
        rows = [make_row(k, match_time_remaining_s=1.0) for k in range(2000)]   # no pacing
        cmds, _ = run_rows(rows)
        self.assertLessEqual(sum(c["command_fire"] for c in cmds), LIMITS["launcher"]["initial_ammo"])

    def test_no_fire_with_zero_ammo_or_launcher_fault(self):
        cmds, _ = run_rows([make_row(k, ammo_remaining=0) for k in range(100)])
        self.assertFalse(any(c["command_fire"] for c in cmds))
        cmds, _ = run_rows([make_row(k, launcher_fault=1) for k in range(100)])
        self.assertFalse(any(c["command_fire"] for c in cmds))

    def test_no_fire_on_stale_detection(self):
        rows = []
        for k in range(100):
            row = make_row(k)
            row["target_0_detection_age_ms"] = "200"    # older than the firing limit
            rows.append(row)
        cmds, _ = run_rows(rows)
        self.assertFalse(any(c["command_fire"] for c in cmds))

    def test_no_fire_while_launcher_misaligned(self):
        cmds, _ = run_rows([make_row(k, target=(0.0, 5.0, 0.5), aligned=False) for k in range(100)])
        self.assertFalse(any(c["command_fire"] for c in cmds))


class TrackingTests(unittest.TestCase):
    def test_target_kept_through_track_id_change(self):
        rows = [make_row(k, target_v=(0.0, 0.2), track_id=100 if k < 40 else 555) for k in range(80)]
        cmds, controller = run_rows(rows)
        self.assertEqual(cmds[39]["selected_track_id"], 100)
        self.assertEqual(cmds[79]["selected_track_id"], 555)
        self.assertEqual(len(controller.tracker.tracks), 1)   # same physical track, new ID

    def test_coasts_through_short_occlusion(self):
        rows = []
        for k in range(60):
            row = make_row(k, target_v=(0.0, 0.3))
            if 20 <= k < 35:                                 # 0.75 s occlusion
                row["target_0_valid"] = "0"
            rows.append(row)
        cmds, _ = run_rows(rows)
        for cmd in cmds[20:35]:
            self.assertEqual(cmd["selected_track_id"], 100)
            self.assertEqual(cmd["command_fire"], 0)         # never fire on a prediction

    def test_false_detections_are_never_selected(self):
        rows = []
        for k in range(100):
            junk = dict(track_id=900 + k, armor_id=1, x=3.0, y=-2.0, z=0.5, vx=0, vy=0,
                        confidence=0.4, visible=0.3, age=0)
            rows.append(make_row(k, extra_targets=[junk]))
        cmds, _ = run_rows(rows)
        self.assertTrue(all(c["selected_track_id"] == 100 for c in cmds))

    def test_prefers_higher_priority_armor_and_ignores_single_misclassification(self):
        rows = []
        for k in range(60):
            other = dict(track_id=101, armor_id=2, x=3.0, y=-1.0, z=0.5, vx=0, vy=0,
                         confidence=0.99, visible=1.0, age=0)
            row = make_row(k, target=(6.0, 1.0, 0.5), extra_targets=[other])
            if k == 30:
                row["target_0_armor_id"] = "99"              # one misclassified frame
            rows.append(row)
        cmds, _ = run_rows(rows)
        self.assertTrue(all(c["selected_track_id"] == 100 for c in cmds[3:]))


class InterfaceTests(unittest.TestCase):
    def test_one_row_per_observation_with_matching_ids(self):
        rows = [make_row(k) for k in range(50)]
        cmds, _ = run_rows(rows)
        self.assertEqual([c["frame_id"] for c in cmds], list(range(50)))
        self.assertTrue(all(c["scenario_id"] == "unit" for c in cmds))
        self.assertTrue(all(c["command_valid"] == 1 for c in cmds))
        self.assertEqual(list(cmds[0].keys()), COMMAND_FIELDS)

    def test_causality_output_does_not_depend_on_future_rows(self):
        rows = [make_row(k, target_v=(0.1, -0.2)) for k in range(120)]
        full, _ = run_rows(rows)
        prefix, _ = run_rows(rows[:70])
        self.assertEqual(full[:70], prefix)

    def test_missing_columns_do_not_crash(self):
        rows = [{"scenario_id": "bare", "frame_id": str(k), "timestamp_s": str(k * 0.05)} for k in range(10)]
        cmds, controller = run_rows(rows)
        self.assertEqual(len(cmds), 10)
        for cmd in cmds:
            self.assertEqual(cmd["command_fire"], 0)
            self.assertEqual(cmd["drivetrain_brake"], 1)       # missing e-stop -> treated as stop
        self.assertEqual(controller.fallback_count, 0)

    def test_internal_error_yields_safe_stop_row_and_recovers(self):
        import contextlib
        controller = AutonomousController(DEFAULT_INTERFACE, load_params(None))
        real_step = controller.tracker.step

        def failing_step(t, detections):
            if abs(t - 1.0) < 1e-9:
                raise RuntimeError("injected failure")
            return real_step(t, detections)

        controller.tracker.step = failing_step
        with contextlib.redirect_stderr(io.StringIO()):
            cmds = [controller.step(make_row(k))[0] for k in range(40)]
        bad = cmds[20]
        self.assertEqual((bad["command_valid"], bad["drivetrain_brake"], bad["command_fire"],
                          bad["cancel_fire"], bad["controller_state"], bad["frame_id"]),
                         (0, 1, 0, 1, "FAULT", 20))
        assert_within_limits(self, bad)
        self.assertEqual(controller.fallback_count, 1)
        self.assertTrue(all(c["command_valid"] == 1 for i, c in enumerate(cmds) if i != 20))

    def test_new_scenario_resets_state(self):
        rows = [make_row(k) for k in range(40)]
        rows += [dict(make_row(k), scenario_id="second") for k in range(40)]
        cmds, controller = run_rows(rows)
        self.assertEqual(cmds[40]["frame_id"], 0)
        self.assertEqual(cmds[40]["scenario_id"], "second")

    def test_end_to_end_cli(self):
        import subprocess
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            obs = Path(tmp) / "obs.csv"
            rows = [make_row(k) for k in range(40)]
            with open(obs, "w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
            out = Path(tmp) / "cmd.csv"
            result = subprocess.run([sys.executable, str(ROOT / "controller.py"), str(obs), str(out),
                                     str(Path(tmp) / "missing_config.json")],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            with open(out, newline="", encoding="utf-8") as handle:
                out_rows = list(csv.DictReader(handle))
            self.assertEqual(len(out_rows), 40)
            self.assertEqual(list(out_rows[0].keys()), COMMAND_FIELDS)


class RegressionTests(unittest.TestCase):
    """Cases found in code review of the v2 changes."""

    def test_collision_cap_holds_after_wall_projection(self):
        # Robot near the -x wall, yawed 30 degrees, target 6 m away at +90 deg relative
        # bearing: zeroing the world -x component rotates speed onto the body x-axis.
        yaw = math.radians(30.0)
        bearing = yaw + math.pi / 2
        target = (-7.6 + 6.0 * math.cos(bearing), 6.0 * math.sin(bearing), 0.5)
        rows = [make_row(k, robot=(-7.6, 0.0, yaw), target=target, collision_warning=1)
                for k in range(40)]
        cmds, _ = run_rows(rows)
        cfg = load_params(None)["drivetrain"]
        for cmd in cmds:
            vx, vy = cmd["command_velocity_x_body_mps"], cmd["command_velocity_y_body_mps"]
            self.assertLessEqual(vx, cfg["collision_max_forward_mps"] + 1e-9)
            self.assertLessEqual(math.hypot(vx, vy), cfg["collision_max_speed_mps"] + 1e-9)

    def test_field_edge_decision_has_hysteresis(self):
        # Target far outside along +x, so the policy always wants to drive outward.
        def run(xs):
            rows = [make_row(k, robot=(x, 0.0, 0.0), target=(16.0, 0.0, 0.5)) for k, x in enumerate(xs)]
            return [c["command_velocity_x_body_mps"] for c in run_rows(rows)[0]]

        rng = random.Random(3)
        noisy_edge = [7.98 + rng.gauss(0.0, 0.03) for _ in range(200)]   # pose noise at the wall
        self.assertTrue(all(vx <= 1e-9 for vx in run(noisy_edge)))
        # Clearly outside, then 5 cm outside: stays in "outside" mode and keeps tracking.
        self.assertGreater(run([8.5] * 30 + [8.05] * 30)[-1], 1.0)
        # Back fully inside: the wall rule applies again.
        self.assertLessEqual(run([8.5] * 30 + [7.95] * 30)[-1], 1e-9)

    def test_fallback_row_advances_clock_so_rate_limits_hold(self):
        import contextlib
        controller = AutonomousController(DEFAULT_INTERFACE, load_params(None))
        real_step = controller.tracker.step

        def failing_step(t, detections):
            if abs(t - 0.15) < 1e-9:
                raise RuntimeError("injected failure")
            return real_step(t, detections)

        controller.tracker.step = failing_step
        rows = [make_row(k, target=(0.0, 5.0, 0.5), aligned=False) for k in range(12)]
        with contextlib.redirect_stderr(io.StringIO()):
            cmds = [controller.step(row)[0] for row in rows]
        self.assertEqual(cmds[3]["command_valid"], 0)
        self.assertEqual(cmds[3]["command_launcher_yaw_rad"], cmds[2]["command_launcher_yaw_rad"])
        lim, d = LIMITS["launcher"], LIMITS["drivetrain"]
        for prev, cur in zip(cmds, cmds[1:]):
            self.assertLessEqual(abs(cur["command_launcher_yaw_rad"] - prev["command_launcher_yaw_rad"]),
                                 lim["max_yaw_rate_radps"] * 0.05 + 1e-6)
            if cur["drivetrain_brake"]:
                continue        # the safe-stop row itself is a braking override
            dv = math.hypot(cur["command_velocity_x_body_mps"] - prev["command_velocity_x_body_mps"],
                            cur["command_velocity_y_body_mps"] - prev["command_velocity_y_body_mps"])
            self.assertLessEqual(dv, d["max_linear_acceleration_mps2"] * 0.05 + 1e-6)

    def test_output_timestamps_never_move_backward(self):
        rows = [make_row(k) for k in range(30)]
        rows[10]["timestamp_s"] = "0.2"          # jumps back in time
        rows[11]["timestamp_s"] = ""             # missing
        cmds, _ = run_rows(rows)
        stamps = [float(c["timestamp_s"]) for c in cmds]
        self.assertTrue(all(b > a for a, b in zip(stamps, stamps[1:])))
        for i in (0, 9, 12, 29):                 # good rows keep the input text exactly
            self.assertEqual(cmds[i]["timestamp_s"], rows[i]["timestamp_s"])

    def test_repairs_and_malformed_detections_are_logged(self):
        controller = AutonomousController(DEFAULT_INTERFACE, load_params(None))
        controller.step(make_row(0))
        row = make_row(1)
        row["frame_id"] = ""
        row["target_0_x_world_m"] = "garbage"
        cmd, diag = controller.step(row)
        self.assertEqual(cmd["frame_id"], 1)
        self.assertIn("frame_id_repaired", diag["issues"])
        self.assertIn("malformed:target_0", diag["issues"])

    def test_dead_zone_flips_limit_when_bearing_wraps(self):
        # Target behind the robot crossing the +/-pi bearing (y goes from +1 to -1.5).
        rows = [make_row(k, target=(-5.0, 1.0, 0.5), target_v=(0.0, -0.5), aligned=False)
                for k in range(100)]
        cmds, _ = run_rows(rows)
        lim = LIMITS["launcher"]
        self.assertAlmostEqual(cmds[30]["command_launcher_yaw_rad"], lim["yaw_max_rad"], places=6)
        self.assertAlmostEqual(cmds[99]["command_launcher_yaw_rad"], lim["yaw_min_rad"], places=6)


class ComplianceTests(unittest.TestCase):
    """Published limits hold on every frame, including transitions into safety rules."""

    def assert_rates_within_limits(self, cmds):
        d, lim = LIMITS["drivetrain"], LIMITS["launcher"]
        for prev, cur in zip(cmds, cmds[1:]):
            dt = float(cur["timestamp_s"]) - float(prev["timestamp_s"])
            self.assertLessEqual(abs(cur["command_launcher_yaw_rad"] - prev["command_launcher_yaw_rad"]),
                                 lim["max_yaw_rate_radps"] * dt + 1e-6)
            self.assertLessEqual(abs(cur["command_launcher_pitch_rad"] - prev["command_launcher_pitch_rad"]),
                                 lim["max_pitch_rate_radps"] * dt + 1e-6)
            if cur["drivetrain_brake"]:
                continue        # zero command + brake = controlled stop (required when movement is not allowed)
            dv = math.hypot(cur["command_velocity_x_body_mps"] - prev["command_velocity_x_body_mps"],
                            cur["command_velocity_y_body_mps"] - prev["command_velocity_y_body_mps"])
            self.assertLessEqual(dv, d["max_linear_acceleration_mps2"] * dt + 1e-6)
            dw = abs(cur["command_angular_velocity_z_radps"] - prev["command_angular_velocity_z_radps"])
            self.assertLessEqual(dw, d["max_angular_acceleration_radps2"] * dt + 1e-6)

    def test_acceleration_limit_holds_when_collision_warning_starts(self):
        rows = [make_row(k, target=(9.0, 2.0, 0.5), collision_warning=int(k >= 40)) for k in range(80)]
        cmds, _ = run_rows(rows)
        self.assertGreater(cmds[39]["command_velocity_x_body_mps"], 1.0)      # was driving fast
        self.assertLessEqual(cmds[79]["command_velocity_x_body_mps"],
                             load_params(None)["drivetrain"]["collision_max_forward_mps"] + 1e-9)
        self.assert_rates_within_limits(cmds)

    def test_acceleration_limit_holds_when_entering_wall_margin(self):
        rows = [make_row(k, robot=(7.0 if k < 40 else 7.6, 0.0, 0.0), target=(14.0, 0.0, 0.5))
                for k in range(80)]
        cmds, _ = run_rows(rows)
        self.assertGreater(cmds[39]["command_velocity_x_body_mps"], 1.0)
        self.assertLessEqual(cmds[79]["command_velocity_x_body_mps"], 1e-9)
        self.assert_rates_within_limits(cmds)

    def test_launcher_command_never_jumps_at_emergency_stop(self):
        # Launcher slewing toward a target at ~1.2 rad; at the e-stop the replayed
        # launcher reports a very different position.
        rows = []
        for k in range(60):
            row = make_row(k, target=(2.0, 5.0, 0.5), aligned=False, emergency_stop=int(20 <= k < 30))
            if 20 <= k < 30:
                row["launcher_yaw_rad"] = "-2.5"
            rows.append(row)
        cmds, _ = run_rows(rows)
        self.assertEqual(cmds[25]["command_launcher_yaw_rad"], cmds[19]["command_launcher_yaw_rad"])
        self.assert_rates_within_limits(cmds)

    def test_duplicate_timestamps_are_copied_unchanged(self):
        rows = [make_row(k) for k in range(20)]
        rows[10]["timestamp_s"] = rows[9]["timestamp_s"]
        cmds, _ = run_rows(rows)
        self.assertEqual([c["timestamp_s"] for c in cmds], [r["timestamp_s"] for r in rows])


class ParsingAndInterfaceTests(unittest.TestCase):
    def test_parsers_handle_whitespace_empty_and_non_finite_values(self):
        from heat_controller.observation import parse_bool, parse_float, parse_int
        self.assertEqual(parse_float(" 1.5 "), 1.5)
        self.assertEqual(parse_float("1e3"), 1000.0)
        for bad in (None, "", "   ", "nan", "inf", "-inf", "abc"):
            self.assertIsNone(parse_float(bad), bad)
        self.assertEqual(parse_int("3.0"), 3)
        self.assertIsNone(parse_int(""))
        for text, value in (("1", True), ("0", False), (" TRUE ", True), ("no", False), ("2", True), ("0.0", False)):
            self.assertIs(parse_bool(text), value, text)
        for bad in (None, "", "maybe"):
            self.assertIsNone(parse_bool(bad), bad)

    def test_diagnostics_off_gives_identical_commands(self):
        rows = [make_row(k, target_v=(0.1, -0.2), emergency_stop=int(30 <= k < 35)) for k in range(80)]
        with_diag = AutonomousController(DEFAULT_INTERFACE, load_params(None))
        without = AutonomousController(DEFAULT_INTERFACE, load_params(None), diagnostics=False)
        for row in rows:
            cmd_a, diag_a = with_diag.step(row)
            cmd_b, diag_b = without.step(row)
            self.assertEqual(cmd_a, cmd_b)
            self.assertIsInstance(diag_a, dict)
            self.assertIsNone(diag_b)

    def test_missing_input_file_fails_cleanly_without_creating_outputs(self):
        import subprocess
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            out, log = Path(tmp) / "cmd.csv", Path(tmp) / "diag.csv"
            result = subprocess.run([sys.executable, str(ROOT / "controller.py"), str(Path(tmp) / "nope.csv"),
                                     str(out), str(Path(tmp) / "cfg.json"), "--log", str(log)],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 2)
            self.assertIn("error", result.stderr)
            self.assertFalse(out.exists())
            self.assertFalse(log.exists())


if __name__ == "__main__":
    unittest.main()
