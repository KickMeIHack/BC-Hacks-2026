"""Small math helpers shared by all controller stages."""
from __future__ import annotations

import math
from typing import Tuple


def clamp(value: float, low: float, high: float) -> float:
    """Limit `value` to the closed interval [low, high]."""
    return low if value < low else high if value > high else value


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def slew(current: float, target: float, max_step: float) -> float:
    """Move `current` toward `target` by at most `max_step`."""
    return current + clamp(target - current, -max_step, max_step)


def body_to_world(vx_body: float, vy_body: float, yaw: float) -> Tuple[float, float]:
    """Rotate a body-frame vector (forward, left) into the world frame."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx_body - s * vy_body, s * vx_body + c * vy_body


def world_to_body(vx_world: float, vy_world: float, yaw: float) -> Tuple[float, float]:
    """Rotate a world-frame vector into the body frame (forward, left)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx_world + s * vy_world, -s * vx_world + c * vy_world


def limit_norm(x: float, y: float, max_norm: float) -> Tuple[float, float]:
    """Scale (x, y) down so that its length does not exceed `max_norm`."""
    norm = math.hypot(x, y)
    if norm <= max_norm or norm == 0.0:
        return x, y
    scale = max_norm / norm
    return x * scale, y * scale
