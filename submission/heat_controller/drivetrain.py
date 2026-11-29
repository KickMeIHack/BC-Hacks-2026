"""Stage 7 - drivetrain command (body frame).

Policy: hold a preferred stand-off range to the target and keep it centred
on the chassis axis (proportional control on range error and bearing, with
the lateral axis strafing toward the target side while the chassis turns).

Command shaping, applied in this order:
1. speed scaling when system health is degraded,
2. safety constraints on the *target* velocity: collision warning (at most a
   slow forward creep and a reduced speed, inside the envelope the published
   evaluator treats as safe), field boundaries (no motion toward a nearby
   wall while inside the field), and the collision forward cap once more
   (the wall projection can rotate speed onto the forward axis),
3. the published acceleration limits (linear and angular) relative to the
   previous command, so the command approaches the constrained target at the
   fastest permitted rate and never changes faster than the limits allow,
4. the published velocity limits.
If the safety supervisor forbids motion (e-stop, disabled, movement not
allowed, fault, localization lost), the output is zero with the brake set:
the rules require a zero command there, and the brake requests the
drivetrain's own controlled stop.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from .geometry import body_to_world, clamp, limit_norm, world_to_body, wrap_angle
from .pose import Pose
from .safety import SafetyStatus


@dataclass
class DriveCommand:
    vx: float
    vy: float
    wz: float
    brake: bool


class DrivetrainController:
    def __init__(self, interface: Dict[str, Any], params: Dict[str, Any]):
        self.limits = interface["drivetrain"]
        self.field = interface["field"]
        self.cfg = params["drivetrain"]
        self.reset()

    def reset(self) -> None:
        self._prev: Optional[Tuple[float, float, float]] = None
        self._outside_field = False

    def stop(self) -> DriveCommand:
        """Zero command with the brake set; the next command ramps up from rest."""
        self._prev = (0.0, 0.0, 0.0)
        return DriveCommand(0.0, 0.0, 0.0, brake=True)

    # ----------------------------------------------------------------- API
    def command(self, pose: Optional[Pose], target_xy: Optional[Tuple[float, float]],
                last_known_xy: Optional[Tuple[float, float]], safety: SafetyStatus,
                dt: float) -> DriveCommand:
        if not safety.drive_allowed or pose is None:
            return self.stop()
        if self._prev is None:   # start ramping from the robot's actual motion
            self._prev = self._velocity_limits(pose.vx_body, pose.vy_body, pose.yaw_rate)

        vx, vy, wz = self._desired(pose, target_xy, last_known_xy)
        vx, vy, wz = vx * safety.speed_scale, vy * safety.speed_scale, wz * safety.speed_scale
        vx, vy = self._safety_constraints(vx, vy, pose, safety)
        vx, vy, wz = self._acceleration_limits(vx, vy, wz, dt)
        vx, vy, wz = self._velocity_limits(vx, vy, wz)
        self._prev = (vx, vy, wz)
        return DriveCommand(vx, vy, wz, brake=False)

    # ------------------------------------------------------------- policy
    def _desired(self, pose: Pose, target_xy, last_known_xy) -> Tuple[float, float, float]:
        cfg = self.cfg
        if target_xy is not None:
            dx, dy = target_xy[0] - pose.x, target_xy[1] - pose.y
            distance = math.hypot(dx, dy)
            bearing = wrap_angle(math.atan2(dy, dx) - pose.yaw)
            vx = clamp(cfg["range_gain"] * (distance - cfg["standoff_m"]),
                       -cfg["max_range_speed_mps"], cfg["max_range_speed_mps"])
            vy = clamp(cfg["lateral_gain"] * bearing,
                       -cfg["max_lateral_speed_mps"], cfg["max_lateral_speed_mps"])
            wz = clamp(cfg["yaw_gain"] * bearing, -cfg["max_yaw_rate_radps"], cfg["max_yaw_rate_radps"])
            return vx, vy, wz
        if last_known_xy is not None:
            # Search: stay put and turn toward where the target was last seen.
            dx, dy = last_known_xy[0] - pose.x, last_known_xy[1] - pose.y
            bearing = wrap_angle(math.atan2(dy, dx) - pose.yaw)
            rate = cfg["search_yaw_rate_radps"]
            return 0.0, 0.0, clamp(cfg["yaw_gain"] * bearing, -rate, rate)
        return 0.0, 0.0, 0.0

    # ------------------------------------------------------------ shaping
    def _acceleration_limits(self, vx: float, vy: float, wz: float, dt: float):
        dt = clamp(dt, 0.0, self.cfg["max_dt_s"])
        pvx, pvy, pwz = self._prev
        max_dv = self.limits["max_linear_acceleration_mps2"] * dt * self.cfg["limit_safety_factor"]
        dvx, dvy = limit_norm(vx - pvx, vy - pvy, max_dv)
        max_dw = self.limits["max_angular_acceleration_radps2"] * dt * self.cfg["limit_safety_factor"]
        return pvx + dvx, pvy + dvy, pwz + clamp(wz - pwz, -max_dw, max_dw)

    def _safety_constraints(self, vx: float, vy: float, pose: Pose,
                            safety: SafetyStatus) -> Tuple[float, float]:
        cfg = self.cfg
        if safety.collision_warning:
            vx = min(vx, cfg["collision_max_forward_mps"])
            vx, vy = limit_norm(vx, vy, cfg["collision_max_speed_mps"])
        vx, vy = self._boundary_filter(vx, vy, pose)
        if safety.collision_warning and vx > cfg["collision_max_forward_mps"]:
            # Zeroing a world-frame component near a wall can rotate speed onto
            # the forward axis. Scale back uniformly: the world-frame direction,
            # and with it the wall rule, is preserved.
            scale = cfg["collision_max_forward_mps"] / vx
            vx, vy = vx * scale, vy * scale
        return vx, vy

    def _boundary_filter(self, vx: float, vy: float, pose: Pose) -> Tuple[float, float]:
        """Remove any velocity component that points at a wall closer than the margin.

        Applied only while the robot is inside the field. Once the robot is
        reported clearly outside it (more than `outside_field_band_m` beyond a
        wall), the configured walls no longer describe its surroundings and
        the normal policy is followed; e-stop, disable, localization loss and
        the collision caps still apply. The inside/outside decision has
        hysteresis: it switches to "outside" only beyond the band and back to
        "inside" only once the robot is fully back in the field, so pose noise
        near a wall cannot toggle the rule from frame to frame.
        """
        f = self.field
        west, east = pose.x - f["x_min_m"], f["x_max_m"] - pose.x
        south, north = pose.y - f["y_min_m"], f["y_max_m"] - pose.y
        clearance = min(west, east, south, north)
        if clearance < -self.cfg["outside_field_band_m"]:
            self._outside_field = True
        elif clearance >= 0.0:
            self._outside_field = False
        if self._outside_field:
            return vx, vy
        margin = self.cfg["boundary_margin_m"]
        wx, wy = body_to_world(vx, vy, pose.yaw)
        if west < margin:
            wx = max(wx, 0.0)
        if east < margin:
            wx = min(wx, 0.0)
        if south < margin:
            wy = max(wy, 0.0)
        if north < margin:
            wy = min(wy, 0.0)
        return world_to_body(wx, wy, pose.yaw)

    def _velocity_limits(self, vx: float, vy: float, wz: float) -> Tuple[float, float, float]:
        k = self.cfg["limit_safety_factor"]
        lim = self.limits
        vx = clamp(vx, -lim["max_velocity_x_mps"] * k, lim["max_velocity_x_mps"] * k)
        vy = clamp(vy, -lim["max_velocity_y_mps"] * k, lim["max_velocity_y_mps"] * k)
        vx, vy = limit_norm(vx, vy, lim["max_planar_speed_mps"] * k)
        wz = clamp(wz, -lim["max_angular_velocity_radps"] * k, lim["max_angular_velocity_radps"] * k)
        return vx, vy, wz
