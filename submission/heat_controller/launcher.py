"""Stages 8-9 - launcher aim, projectile speed and interception estimate.

Aim models (controller_config.json -> launcher.aim_model):

* "line_of_sight" (default): yaw/pitch point straight at the estimated
  target position. This is the convention of the published reference command
  (ideal_pitch = atan2(z, horizontal distance)), i.e. drop compensation is
  assumed to happen downstream in the launcher using the commanded speed.
* "ballistic": full solution with gravity drop and target-motion lead
  (relative to the robot's own velocity, which the projectile inherits),
  solved by fixed-point iteration on the flight time.

Projectile speed: the lowest speed (within limits) that keeps both the flight
time and the uncompensated gravity drop inside their budgets, so long shots
are fast and flat while short shots are not needlessly hot.

Setpoints are slew-limited to the published launcher yaw/pitch rates and
clamped to the yaw/pitch ranges. When the safety supervisor withholds the
launcher, the setpoint holds the launcher's measured position. If the launcher
is not where it was last commanded, that hold makes the setpoint jump, but
commanding the position the launcher already has moves nothing, so the hold is
exempt from the slew limit.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from .geometry import clamp, slew, wrap_angle
from .observation import Observation
from .pose import Pose
from .tracking import Track


@dataclass
class AimSolution:
    yaw: float            # desired launcher yaw, relative to the chassis
    pitch: float          # desired launcher pitch
    distance: float       # horizontal distance to the aim point
    sigma_rad: float      # 1-sigma angular uncertainty of the target estimate
    reachable: bool       # inside launcher limits (and ballistic range)


@dataclass
class LauncherCommand:
    yaw: float
    pitch: float
    speed: float
    slewing: bool         # setpoint still being rate-limited toward the solution


class LauncherController:
    def __init__(self, interface: Dict[str, Any], params: Dict[str, Any]):
        self.lim = interface["launcher"]
        self.cfg = params["launcher"]
        self.ballistic = str(self.cfg["aim_model"]).lower() == "ballistic"
        self.reset()

    def reset(self) -> None:
        self._yaw: Optional[float] = None
        self._pitch: Optional[float] = None
        self._speed = float(self.lim["default_projectile_speed_mps"])

    @property
    def speed(self) -> float:
        return self._speed

    def hold_setpoint(self) -> Tuple[float, float]:
        """Current (yaw, pitch) setpoint clamped to travel; (0, 0) before the first frame."""
        lim = self.lim
        return (clamp(self._yaw or 0.0, lim["yaw_min_rad"], lim["yaw_max_rad"]),
                clamp(self._pitch or 0.0, lim["pitch_min_rad"], lim["pitch_max_rad"]))

    # -------------------------------------------------------------- speed
    def select_speed(self, distance: float) -> float:
        g = self.cfg["gravity_mps2"]
        for_flight_time = distance / self.cfg["max_flight_time_s"]
        for_drop = distance * math.sqrt(g / (2.0 * self.cfg["max_drop_m"]))
        return clamp(max(for_flight_time, for_drop),
                     self.lim["projectile_speed_min_mps"], self.lim["projectile_speed_max_mps"])

    # ---------------------------------------------------------- aim point
    def solve(self, pose: Pose, track: Track, speed: float) -> AimSolution:
        if self.ballistic:
            distance, dx, dy, pitch, reachable = self._ballistic_solution(pose, track, speed)
        else:
            dx, dy = track.x - pose.x, track.y - pose.y
            distance = max(math.hypot(dx, dy), 0.05)
            pitch, reachable = math.atan2(track.z, distance), True
        yaw = wrap_angle(math.atan2(dy, dx) - pose.yaw)
        sigma = math.hypot(track.position_sigma, math.sqrt(max(track.z_var, 0.0))) / distance
        reachable = (reachable
                     and self.lim["yaw_min_rad"] <= yaw <= self.lim["yaw_max_rad"]
                     and self.lim["pitch_min_rad"] <= pitch <= self.lim["pitch_max_rad"])
        return AimSolution(yaw, pitch, distance, sigma, reachable)

    def _ballistic_solution(self, pose: Pose, track: Track, speed: float):
        """Lead + drop solution by fixed-point iteration on the flight time."""
        rvx, rvy = pose.world_velocity()
        rel_vx, rel_vy = track.vx - rvx, track.vy - rvy
        flight_time = 0.0
        for _ in range(4):
            dx = track.x + rel_vx * flight_time - pose.x
            dy = track.y + rel_vy * flight_time - pose.y
            distance = max(math.hypot(dx, dy), 0.05)
            pitch, reachable = self._ballistic_pitch(distance, track.z, speed)
            flight_time = distance / (speed * max(math.cos(pitch), 0.1))
        return distance, dx, dy, pitch, reachable

    def _ballistic_pitch(self, distance: float, height: float, speed: float):
        """Low-arc launch angle hitting (distance, height); (angle, solvable)."""
        g = self.cfg["gravity_mps2"]
        v2 = speed * speed
        disc = v2 * v2 - g * (g * distance * distance + 2.0 * height * v2)
        if disc < 0.0:
            return math.atan2(height, distance), False
        return math.atan((v2 - math.sqrt(disc)) / (g * distance)), True

    # ------------------------------------------------------------ command
    def command(self, aim: Optional[AimSolution], obs: Observation, hold: bool,
                dt: float) -> LauncherCommand:
        lim = self.lim
        if self._yaw is None or self._pitch is None:   # start from the measured position
            self._yaw = obs.launcher_yaw if obs.launcher_yaw is not None else 0.0
            self._pitch = obs.launcher_pitch if obs.launcher_pitch is not None else 0.0

        if hold:
            # Not permitted to move the launcher: hold its measured position.
            target_yaw = obs.launcher_yaw if obs.launcher_yaw is not None else self._yaw
            target_pitch = obs.launcher_pitch if obs.launcher_pitch is not None else self._pitch
            self._yaw, self._pitch = target_yaw, target_pitch
        else:
            target_yaw = aim.yaw if aim is not None else self._yaw
            target_pitch = aim.pitch if aim is not None else self._pitch
            if not lim["yaw_min_rad"] <= target_yaw <= lim["yaw_max_rad"]:
                target_yaw = self._dead_zone_park(target_yaw)
            step_dt = clamp(dt, 0.0, self.cfg["max_dt_s"])
            self._yaw = slew(self._yaw, target_yaw, lim["max_yaw_rate_radps"] * step_dt)
            self._pitch = slew(self._pitch,
                               clamp(target_pitch, lim["pitch_min_rad"], lim["pitch_max_rad"]),
                               lim["max_pitch_rate_radps"] * step_dt)
        self._yaw = clamp(self._yaw, lim["yaw_min_rad"], lim["yaw_max_rad"])
        self._pitch = clamp(self._pitch, lim["pitch_min_rad"], lim["pitch_max_rad"])
        slewing = abs(self._yaw - target_yaw) > 1e-6 or abs(self._pitch - target_pitch) > 1e-6

        desired_speed = (self.select_speed(aim.distance) if aim is not None
                         else float(lim["default_projectile_speed_mps"]))
        self._speed = slew(self._speed, desired_speed,
                           self.cfg["speed_slew_mps_per_s"] * clamp(dt, 0.0, self.cfg["max_dt_s"]))
        self._speed = clamp(self._speed, lim["projectile_speed_min_mps"], lim["projectile_speed_max_mps"])
        return LauncherCommand(self._yaw, self._pitch, self._speed, slewing)

    def _dead_zone_park(self, yaw: float) -> float:
        """Yaw limit to wait at while the target is behind the launcher's travel.

        The launcher cannot rotate through the rear dead zone, so the best it
        can do is the limit with the smaller angular error to the target.
        When the bearing wraps through +/-pi this flips to the other limit and
        the launcher sweeps across the front arc once. Across 30-45 generated
        scenarios this beat both "stay on the current side" and "predict the
        exit side" (see docs/ALGORITHM.md).
        """
        lo, hi = self.lim["yaw_min_rad"], self.lim["yaw_max_rad"]
        return lo if abs(wrap_angle(yaw - lo)) < abs(wrap_angle(yaw - hi)) else hi
