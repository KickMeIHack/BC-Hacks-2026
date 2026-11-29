"""The controller: one call to `step(row)` per observation frame.

    command(t) = controller(observation(t), state(t-1))

`step` only ever sees the current row; everything it remembers lives in the
stage objects below. Each frame runs the recommended pipeline:

    1  validate observation          (observation.parse_observation)
    2  update clock + pose estimate  (pose.PoseEstimator)
    3  safety supervisor             (safety.SafetySupervisor)
    4  filter + associate detections (tracking.TrackManager)
    5  select / keep target          (targeting.TargetSelector)
    6  estimate target motion        (Kalman filter inside each track)
    7  drivetrain command            (drivetrain.DrivetrainController)
    8  launcher yaw / pitch / speed  (launcher.LauncherController)
    9  interception estimate        (launcher.AimSolution)
    10 firing decision               (fire_control.FireController)
    11 safety restrictions + clamping (inside each stage, safety has priority)
    12 write the command row
"""
from __future__ import annotations

import math
import sys
import traceback
from typing import Any, Dict, List, Optional, Tuple

from .drivetrain import DrivetrainController
from .fire_control import FireController
from .launcher import LauncherController
from .observation import parse_float, parse_int, parse_observation
from .pose import PoseEstimator
from .safety import SafetySupervisor
from .targeting import TargetSelector
from .tracking import TrackManager

COMMAND_FIELDS = [
    "scenario_id", "frame_id", "timestamp_s", "controller_state", "selected_track_id",
    "command_valid", "command_velocity_x_body_mps", "command_velocity_y_body_mps",
    "command_angular_velocity_z_radps", "drivetrain_brake", "command_launcher_yaw_rad",
    "command_launcher_pitch_rad", "command_projectile_speed_mps", "command_fire", "cancel_fire",
]

DIAGNOSTIC_FIELDS = [
    "frame_id", "time_s", "state", "fire_reason", "safety_mode", "safety_reasons",
    "target_uid", "track_id", "armor_id", "confirmed", "visible", "est_x", "est_y", "est_z",
    "est_vx", "est_vy", "est_sigma_m", "distance_m", "aim_yaw", "aim_pitch", "cmd_yaw",
    "cmd_pitch", "launcher_alignment_rad", "tracks", "accepted", "rejected", "reassociated",
    "outliers", "ammo_left", "issues",
]


def _r(value: float, digits: int = 6) -> float:
    return round(float(value), digits)


class AutonomousController:
    def __init__(self, interface: Dict[str, Any], params: Dict[str, Any],
                 diagnostics: bool = True):
        """`diagnostics=False` skips building the per-frame diagnostics row."""
        self.diagnostics = diagnostics
        self.max_targets = int(interface.get("max_targets", 4))
        self.nominal_dt = 1.0 / float(interface.get("observation_rate_hz", 20))
        max_age = interface["evaluation"]["max_detection_age_ms"]

        self.pose = PoseEstimator(params)
        self.safety = SafetySupervisor(params["safety"], params["drivetrain"])
        self.tracker = TrackManager(params, max_age)
        self.selector = TargetSelector(params)
        self.drive = DrivetrainController(interface, params)
        self.launcher = LauncherController(interface, params)
        self.fire = FireController(interface, params)
        self.fallback_count = 0
        self.reset(None)

    def reset(self, scenario_id: Optional[str]) -> None:
        """Clear all memory (called when a new scenario starts)."""
        self.scenario_id = scenario_id
        self._t: Optional[float] = None
        self._stamp_out: Optional[float] = None
        self._frame: Optional[int] = None
        self._last_target_xy: Optional[Tuple[float, float]] = None
        for stage in (self.pose, self.tracker, self.selector, self.drive, self.launcher, self.fire):
            stage.reset()

    # ------------------------------------------------------------------ API
    def step(self, row: Dict[str, str]) -> Tuple[Dict[str, Any], Optional[Dict[str, Any]]]:
        """Return (command row, diagnostics row or None) for one observation row."""
        self._row_identity: Optional[Tuple[str, int, Any]] = None
        try:
            return self._step(row)
        except Exception as exc:   # never crash, never skip a row
            return self._fallback(row, exc)

    # ------------------------------------------------------------ internals
    def _begin_row(self, row: Dict[str, str], issues: List[str],
                   dt_hint: Optional[float] = None) -> Tuple[str, int, Any, float, float]:
        """Identity and clock for a new row: (scenario, frame, stamp, t, dt).

        scenario_id and frame_id are copied from the row; missing values are
        repaired (and logged in `issues`). Controller time is monotonic: an
        unusable or non-increasing timestamp is replaced by the previous time
        plus the nominal period. The output timestamp is the observation's own
        text whenever that keeps the file in chronological order, and the
        repaired time only when the input is missing or moves backward. Used
        by both the normal path and the fallback row, so the clock always
        advances once per row written.
        """
        scenario = (row.get("scenario_id") or "").strip()
        if not scenario:
            scenario = self.scenario_id or "unknown"
            issues.append("scenario_id_repaired")
        if scenario != self.scenario_id:
            self.reset(scenario)
        frame = parse_int(row.get("frame_id"))
        if frame is None:
            frame = 0 if self._frame is None else self._frame + 1
            issues.append("frame_id_repaired")
        raw = (row.get("timestamp_s") or "").strip()
        stamp_in = parse_float(raw)
        if self._t is None and stamp_in is not None:
            t, dt = stamp_in, (dt_hint if dt_hint and dt_hint > 0 else self.nominal_dt)
        elif self._t is not None and stamp_in is not None and stamp_in > self._t:
            t, dt = stamp_in, stamp_in - self._t
        else:
            t = 0.0 if self._t is None else self._t + self.nominal_dt
            dt = self.nominal_dt
            issues.append("timestamp_repaired")
        # Output: the observation's own timestamp text whenever it keeps the
        # file in chronological order (equal is allowed); otherwise the
        # repaired controller time.
        if stamp_in is not None and (self._stamp_out is None or stamp_in >= self._stamp_out):
            stamp, self._stamp_out = raw, stamp_in
        else:
            stamp, self._stamp_out = _r(t), t
        self._t, self._frame = t, frame
        return scenario, frame, stamp, t, dt

    def _step(self, row: Dict[str, str]):
        obs = parse_observation(row, self.max_targets)
        scenario, frame, stamp, t, dt = self._begin_row(row, obs.issues, obs.dt_s)
        self._row_identity = (scenario, frame, stamp)

        pose = self.pose.update(obs, dt)
        safety = self.safety.assess(obs, pose)
        report = self.tracker.step(t, obs.detections)
        target = self.selector.select(self.tracker.tracks, t, pose)
        if target is not None:
            self._last_target_xy = (target.x, target.y)

        aim = None
        if target is not None and pose is not None and pose.reliable:
            speed = obs.projectile_speed or self.launcher.speed
            aim = self.launcher.solve(pose, target, speed)
        launcher = self.launcher.command(aim, obs, hold=not safety.launcher_allowed, dt=dt)
        drive = self.drive.command(pose, (target.x, target.y) if target else None,
                                   self._last_target_xy, safety, dt)
        decision = self.fire.decide(t, obs, safety, pose, target, aim, launcher)
        state = self._state(safety, target, aim, decision)

        command = {
            "scenario_id": scenario,
            "frame_id": frame,
            "timestamp_s": stamp,
            "controller_state": state,
            "selected_track_id": target.track_id if target is not None and target.track_id is not None else -1,
            "command_valid": 1,
            "command_velocity_x_body_mps": _r(drive.vx),
            "command_velocity_y_body_mps": _r(drive.vy),
            "command_angular_velocity_z_radps": _r(drive.wz),
            "drivetrain_brake": int(drive.brake),
            "command_launcher_yaw_rad": _r(launcher.yaw),
            "command_launcher_pitch_rad": _r(launcher.pitch),
            "command_projectile_speed_mps": _r(launcher.speed, 3),
            "command_fire": int(decision.fire),
            "cancel_fire": int(decision.cancel),
        }
        if not self.diagnostics:
            return command, None
        return command, self._diagnostics(frame, t, state, decision, safety, target, aim,
                                           launcher, obs, report)

    def _state(self, safety, target, aim, decision) -> str:
        if safety.mode != "NORMAL":
            return safety.mode
        if safety.launcher_fault:
            return "FAULT"
        if decision.fire:
            return "FIRE"
        if target is None:
            return "SEARCH"
        if not target.confirmed or target.detection is None:
            return "TRACK"
        if decision.cooling_down:
            return "COOLDOWN"
        if aim is None or not aim.reachable or decision.reason == "out_of_range":
            return "POSITION"
        return "AIM"

    def _diagnostics(self, frame, t, state, decision, safety, target, aim, launcher, obs, report):
        diag: Dict[str, Any] = {key: "" for key in DIAGNOSTIC_FIELDS}
        diag.update(frame_id=frame, time_s=_r(t, 4), state=state, fire_reason=decision.reason,
                    safety_mode=safety.mode, safety_reasons="|".join(safety.reasons),
                    cmd_yaw=_r(launcher.yaw, 5), cmd_pitch=_r(launcher.pitch, 5),
                    tracks=len(self.tracker.tracks), accepted=report.accepted,
                    rejected="|".join(f"{k}:{v}" for k, v in sorted(report.rejected.items())),
                    reassociated=report.reassociated, outliers=report.outliers,
                    ammo_left=decision.ammo_left, issues="|".join(obs.issues))
        if target is not None:
            diag.update(target_uid=target.uid, track_id=target.track_id, armor_id=target.armor_id,
                        confirmed=int(target.confirmed), visible=int(target.detection is not None),
                        est_x=_r(target.x, 4), est_y=_r(target.y, 4), est_z=_r(target.z, 4),
                        est_vx=_r(target.vx, 4), est_vy=_r(target.vy, 4),
                        est_sigma_m=_r(target.position_sigma, 4))
        if aim is not None:
            diag.update(distance_m=_r(aim.distance, 3), aim_yaw=_r(aim.yaw, 5), aim_pitch=_r(aim.pitch, 5))
        if obs.launcher_yaw is not None and obs.launcher_pitch is not None:
            diag["launcher_alignment_rad"] = _r(math.hypot(obs.launcher_yaw - launcher.yaw,
                                                           obs.launcher_pitch - launcher.pitch), 5)
        return diag

    def _fallback(self, row: Dict[str, str], exc: Exception):
        """Safe-stop row used if anything unexpected happens while processing a frame."""
        self.fallback_count += 1
        if self.fallback_count <= 3:
            print(f"warning: frame processing failed ({exc!r}); safe-stop row written",
                  file=sys.stderr)
            traceback.print_exc(file=sys.stderr)
        issues: List[str] = []
        if self._row_identity is not None:      # failed after the clock advanced for this row
            scenario, frame, stamp = self._row_identity
        else:
            try:
                scenario, frame, stamp, _, _ = self._begin_row(row, issues)
            except Exception:
                scenario, frame, stamp = self.scenario_id or "unknown", -1, _r(self._t or 0.0)
        yaw, pitch = self.launcher.hold_setpoint()
        self.drive.stop()
        self.fire.cancel()
        command = {
            "scenario_id": scenario, "frame_id": frame, "timestamp_s": stamp,
            "controller_state": "FAULT", "selected_track_id": -1, "command_valid": 0,
            "command_velocity_x_body_mps": 0.0, "command_velocity_y_body_mps": 0.0,
            "command_angular_velocity_z_radps": 0.0, "drivetrain_brake": 1,
            "command_launcher_yaw_rad": _r(yaw), "command_launcher_pitch_rad": _r(pitch),
            "command_projectile_speed_mps": _r(self.launcher.speed, 3),
            "command_fire": 0, "cancel_fire": 1,
        }
        if not self.diagnostics:
            return command, None
        diag = {key: "" for key in DIAGNOSTIC_FIELDS}
        diag.update(frame_id=frame, state="FAULT", fire_reason="exception",
                    issues="|".join(issues + [repr(exc)]))
        return command, diag
