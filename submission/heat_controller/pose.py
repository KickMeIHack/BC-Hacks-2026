"""Stage 2 - robot pose estimate.

Uses the measured pose when localization is valid and recent (propagated
forward by its reported age). When localization drops out, the pose is
dead-reckoned from the measured body velocities for a limited time; after that
the pose is marked unreliable and the safety supervisor stops the robot.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, Optional

from .geometry import body_to_world, wrap_angle
from .observation import Observation


@dataclass
class Pose:
    x: float
    y: float
    yaw: float
    vx_body: float
    vy_body: float
    yaw_rate: float
    fresh: bool      # measured this frame (not dead-reckoned)
    reliable: bool   # good enough to drive and aim with

    def world_velocity(self):
        return body_to_world(self.vx_body, self.vy_body, self.yaw)


def _integrate(x: float, y: float, yaw: float, vx: float, vy: float, w: float, dt: float):
    """Advance a planar pose by `dt` using body-frame velocities (midpoint heading)."""
    mid_yaw = yaw + 0.5 * w * dt
    dx, dy = body_to_world(vx, vy, mid_yaw)
    return x + dx * dt, y + dy * dt, wrap_angle(yaw + w * dt)


class PoseEstimator:
    def __init__(self, params: Dict[str, Any]):
        cfg = params["safety"]
        self.max_age_ms = float(cfg["max_localization_age_ms"])
        self.max_dead_reckoning_s = float(cfg["max_dead_reckoning_s"])
        self.reset()

    def reset(self) -> None:
        self._pose: Optional[Pose] = None
        self._dead_reckoning_s = 0.0

    def update(self, obs: Observation, dt: float) -> Optional[Pose]:
        vx, vy, w = obs.vel_x_body, obs.vel_y_body, obs.yaw_rate
        measured = (obs.localization_valid and obs.robot_x is not None
                    and obs.robot_y is not None and obs.robot_yaw is not None
                    and 0.0 <= obs.localization_age_ms <= self.max_age_ms)
        if measured:
            lag = obs.localization_age_ms / 1000.0
            x, y, yaw = _integrate(obs.robot_x, obs.robot_y, obs.robot_yaw, vx, vy, w, lag)
            self._dead_reckoning_s = 0.0
            self._pose = Pose(x, y, yaw, vx, vy, w, fresh=True, reliable=True)
        elif self._pose is not None:
            prev = self._pose
            x, y, yaw = _integrate(prev.x, prev.y, prev.yaw, vx, vy, w, dt)
            self._dead_reckoning_s += dt
            reliable = self._dead_reckoning_s <= self.max_dead_reckoning_s
            self._pose = Pose(x, y, yaw, vx, vy, w, fresh=False, reliable=reliable)
        return self._pose
