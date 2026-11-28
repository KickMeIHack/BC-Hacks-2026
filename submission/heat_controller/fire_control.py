"""Stage 10 - firing decision.

A shot is requested only when every gate below passes. The first gate that
fails is reported as the reason (written to the diagnostics log):

    safety            firing permitted, system enabled, no e-stop / fault
    launcher_not_ready launcher_ready and fire_ready reported by the launcher
    cooldown          launcher cooldown and our own cooldown timer have expired
    no_ammo           ammunition left (observed count and our own shot count)
    target            a confirmed target detected *this frame* with fresh data
    localization      robot pose measured this frame (not dead-reckoned)
    unreachable / out_of_range
    launcher_slewing  setpoint has reached the aim solution
    misaligned        measured launcher yaw/pitch agree with the setpoint
    launcher_moving   launcher has settled
    uncertain_estimate target estimate is tight enough
    low_hit_probability expected miss distance below the hit radius
    robot_rotating    chassis is not spinning fast
    ammo_pacing       spread remaining ammunition over the remaining time
    rising_edge       fire was low last frame (one request = one projectile)
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, Optional

from .geometry import wrap_angle
from .launcher import AimSolution, LauncherCommand
from .observation import Observation
from .pose import Pose
from .safety import SafetyStatus
from .tracking import Track


@dataclass
class FireDecision:
    fire: bool
    cancel: bool
    reason: str            # "fire" or the first gate that failed
    cooling_down: bool     # inside the cooldown / pacing interval after a shot


class FireController:
    def __init__(self, interface: Dict[str, Any], params: Dict[str, Any]):
        self.cfg = params["fire_control"]
        self.cooldown_s = float(interface["launcher"]["cooldown_s"])
        self.initial_ammo = int(interface["launcher"]["initial_ammo"])
        self.hit_radius = float(interface["evaluation"]["direct_hit_radius_m"])
        self.reset()

    def reset(self) -> None:
        self.last_shot_t: Optional[float] = None
        self.shots = 0
        self._prev_fire = False
        self._ammo_baseline: Optional[int] = None   # observed count we last synced to
        self._shots_since_baseline = 0

    def cancel(self) -> None:
        """Record that fire was held low this frame (used by the safe-stop fallback row)."""
        self._prev_fire = False

    # -------------------------------------------------------------- ammo
    def ammo_left(self, obs: Observation) -> int:
        """Remaining ammunition: the lower of the observed count and our own count.

        Our count protects against an ammo counter that lags (or never
        decrements); a rise in the observed count (reload) resets the baseline.
        """
        observed = obs.ammo_remaining
        if observed is None:
            baseline = self._ammo_baseline if self._ammo_baseline is not None else self.initial_ammo
            return max(0, baseline - self._shots_since_baseline)
        if self._ammo_baseline is None or observed > self._ammo_baseline:
            self._ammo_baseline = observed
            self._shots_since_baseline = 0
        return max(0, min(observed, self._ammo_baseline - self._shots_since_baseline))

    def pacing_interval(self, obs: Observation, ammo: int) -> float:
        if not self.cfg["ammo_pacing"] or obs.time_remaining_s is None or ammo <= 0:
            return 0.0
        return self.cfg["pacing_factor"] * obs.time_remaining_s / ammo

    # ---------------------------------------------------------- decision
    def decide(self, t: float, obs: Observation, safety: SafetyStatus, pose: Optional[Pose],
               target: Optional[Track], aim: Optional[AimSolution],
               launcher: LauncherCommand) -> FireDecision:
        ammo = self.ammo_left(obs)
        since_shot = math.inf if self.last_shot_t is None else t - self.last_shot_t
        cooling = since_shot < max(self.cooldown_s + self.cfg["cooldown_margin_s"],
                                   self.pacing_interval(obs, ammo))
        reason = self._first_failed_gate(t, obs, safety, pose, target, aim, launcher, ammo, since_shot)
        fire = reason is None
        if fire:
            self.last_shot_t = t
            self.shots += 1
            self._shots_since_baseline += 1
        self._prev_fire = fire
        cancel = (not fire) and (not safety.fire_allowed or ammo <= 0)
        return FireDecision(fire, cancel, "fire" if fire else reason, cooling and not fire)

    def _first_failed_gate(self, t, obs, safety, pose, target, aim, launcher, ammo,
                           since_shot) -> Optional[str]:
        cfg = self.cfg
        if not safety.fire_allowed:
            return "safety"
        if not (obs.launcher_ready and obs.fire_ready):
            return "launcher_not_ready"
        if obs.cooldown_remaining_s > 0.0 or since_shot < self.cooldown_s + cfg["cooldown_margin_s"]:
            return "cooldown"
        if ammo <= 0:
            return "no_ammo"
        if target is None:
            return "no_target"
        if not target.confirmed:
            return "unconfirmed_target"
        if target.detection is None:
            return "target_not_visible"
        if target.detection.age_ms > cfg["max_detection_age_ms"]:
            return "stale_detection"
        if pose is None or not pose.fresh:
            return "localization"
        if aim is None or not aim.reachable:
            return "unreachable"
        if not cfg["min_engagement_range_m"] <= aim.distance <= cfg["max_engagement_range_m"]:
            return "out_of_range"
        if launcher.slewing:
            return "launcher_slewing"
        if obs.launcher_yaw is None or obs.launcher_pitch is None:
            return "no_launcher_feedback"
        alignment = math.hypot(wrap_angle(obs.launcher_yaw - launcher.yaw),
                               obs.launcher_pitch - launcher.pitch)
        if alignment > cfg["max_alignment_error_rad"]:
            return "misaligned"
        max_rate = cfg["max_launcher_rate_radps"]
        if abs(obs.launcher_yaw_rate) > max_rate or abs(obs.launcher_pitch_rate) > max_rate:
            return "launcher_moving"
        if 2.0 * aim.sigma_rad > cfg["max_aim_uncertainty_rad"]:
            return "uncertain_estimate"
        if aim.distance * (alignment + 2.0 * aim.sigma_rad) > self.hit_radius:
            return "low_hit_probability"
        if abs(pose.yaw_rate) > cfg["max_robot_yaw_rate_radps"]:
            return "robot_rotating"
        if since_shot < self.pacing_interval(obs, ammo):
            return "ammo_pacing"
        if self._prev_fire:
            return "rising_edge"
        return None
