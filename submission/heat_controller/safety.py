"""Stage 3 - safety supervisor.

Decides, before anything else, what the controller is permitted to do this
frame. Its output is applied as a hard override by the later stages:

    SAFE_STOP  emergency stop: zero motion + brake, launcher held, no firing
    DISABLED   system disabled: zero motion + brake, launcher held, no firing
    FAULT      system health FAULT: as DISABLED
    NORMAL     normal operation, possibly with restrictions (see reasons)
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

from .observation import Observation
from .pose import Pose


@dataclass
class SafetyStatus:
    mode: str                  # NORMAL | DISABLED | SAFE_STOP | FAULT
    drive_allowed: bool
    launcher_allowed: bool     # launcher may be moved to new setpoints
    fire_allowed: bool
    speed_scale: float
    collision_warning: bool
    launcher_fault: bool
    reasons: List[str] = field(default_factory=list)


class SafetySupervisor:
    def __init__(self, params: Dict[str, Any], drive_params: Dict[str, Any]):
        self.disabled_modes = {m.upper() for m in params["disabled_modes"]}
        self.degraded_scale = float(drive_params["degraded_speed_scale"])

    def assess(self, obs: Observation, pose: Optional[Pose]) -> SafetyStatus:
        if obs.emergency_stop:
            return self._stopped("SAFE_STOP", obs, ["emergency_stop"])
        if not obs.system_enabled or obs.operation_mode in self.disabled_modes:
            return self._stopped("DISABLED", obs, ["system_disabled"])
        if obs.system_health == "FAULT":
            return self._stopped("FAULT", obs, ["system_fault"])

        reasons: List[str] = []
        drive_allowed = obs.movement_allowed
        if not drive_allowed:
            reasons.append("movement_not_allowed")
        pose_ok = pose is not None and pose.reliable
        if not pose_ok:
            reasons.append("localization_lost")
        launcher_allowed = obs.launcher_ready and not obs.launcher_fault
        if obs.launcher_fault:
            reasons.append("launcher_fault")
        elif not obs.launcher_ready:
            reasons.append("launcher_not_ready")
        fire_allowed = obs.firing_allowed and launcher_allowed and pose_ok
        if not obs.firing_allowed:
            reasons.append("firing_not_allowed")
        speed_scale = 1.0
        if obs.system_health != "OK":
            speed_scale = self.degraded_scale
            reasons.append("health_" + obs.system_health.lower())
        if obs.collision_warning:
            reasons.append("collision_warning")
        return SafetyStatus("NORMAL", drive_allowed and pose_ok, launcher_allowed, fire_allowed,
                            speed_scale, obs.collision_warning, obs.launcher_fault, reasons)

    @staticmethod
    def _stopped(mode: str, obs: Observation, reasons: List[str]) -> SafetyStatus:
        return SafetyStatus(mode, False, False, False, 0.0, obs.collision_warning,
                            obs.launcher_fault, reasons)
