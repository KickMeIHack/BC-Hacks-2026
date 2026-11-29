"""Stage 1 - parse and validate one row of observations.csv.

Every field is parsed defensively. Missing, empty, non-numeric or non-finite
values never raise; they fall back to a *conservative* default (for example a
missing `emergency_stop` is treated as an active e-stop) and the problem is
recorded in `Observation.issues` so later stages can react to it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

_TRUE = {"1", "true", "yes", "y", "t"}
_FALSE = {"0", "false", "no", "n", "f"}
_BOOL_TEXT = {**{text: True for text in _TRUE}, **{text: False for text in _FALSE}}


def parse_float(raw: object) -> Optional[float]:
    """Parse a finite float, or return None.

    float() already ignores surrounding whitespace and rejects empty text, so
    no separate strip / empty check is needed (this is the hottest function in
    the controller: ~30 calls per frame).
    """
    if raw is None or raw == "":          # common for empty target slots; skip the exception
        return None
    try:
        value = float(raw if isinstance(raw, str) else str(raw))
    except ValueError:
        return None
    return value if math.isfinite(value) else None


def parse_int(raw: object) -> Optional[int]:
    """Parse an integer (accepts '3' and '3.0'), or return None."""
    value = parse_float(raw)
    return int(round(value)) if value is not None else None


def parse_bool(raw: object) -> Optional[bool]:
    """Parse a 0/1 style boolean, or return None."""
    if raw is None or raw == "":
        return None
    if isinstance(raw, str) and raw in _BOOL_TEXT:     # fast path: exact "0" / "1"
        return _BOOL_TEXT[raw]
    text = str(raw).strip().lower()
    if text in _TRUE:
        return True
    if text in _FALSE:
        return False
    number = parse_float(text)
    return None if number is None else number != 0.0


@dataclass
class Detection:
    """One populated computer-vision target slot."""
    track_id: Optional[int]
    armor_id: Optional[int]
    x: float
    y: float
    z: float
    vx: Optional[float]
    vy: Optional[float]
    confidence: float
    visible_fraction: Optional[float]
    age_ms: float


@dataclass
class Observation:
    """One observation frame with typed, validated fields.

    Row identity (scenario_id, frame_id, timestamp text) is copied to the
    command row by the pipeline straight from the raw CSV row.
    """
    timestamp_s: Optional[float]
    dt_s: Optional[float]
    time_remaining_s: Optional[float]
    # operating / safety state
    system_enabled: bool
    operation_mode: str
    movement_allowed: bool
    firing_allowed: bool
    emergency_stop: bool
    collision_warning: bool
    system_health: str
    # robot state
    robot_x: Optional[float]
    robot_y: Optional[float]
    robot_yaw: Optional[float]
    vel_x_body: float
    vel_y_body: float
    yaw_rate: float
    localization_valid: bool
    localization_age_ms: float
    # launcher state
    launcher_yaw: Optional[float]
    launcher_pitch: Optional[float]
    launcher_yaw_rate: float
    launcher_pitch_rate: float
    projectile_speed: Optional[float]
    launcher_ready: bool
    fire_ready: bool
    cooldown_remaining_s: float
    ammo_remaining: Optional[int]
    launcher_fault: bool
    # perception
    detections: List[Detection] = field(default_factory=list)
    issues: List[str] = field(default_factory=list)


class _FieldReader:
    """Reads typed fields from a CSV row and records anything missing."""

    def __init__(self, row: Dict[str, str]):
        self.row = row
        self.issues: List[str] = []

    def number(self, name: str, default: Optional[float] = None) -> Optional[float]:
        value = parse_float(self.row.get(name))
        if value is None:
            self.issues.append(f"missing:{name}")
            return default
        return value

    def flag(self, name: str, default: bool) -> bool:
        value = parse_bool(self.row.get(name))
        if value is None:
            self.issues.append(f"missing:{name}")
            return default
        return value

    def text(self, name: str, default: str) -> str:
        raw = self.row.get(name)
        if raw is None or not str(raw).strip():
            self.issues.append(f"missing:{name}")
            return default
        return str(raw).strip()


def _parse_detection(row: Dict[str, str], slot: int) -> Optional[Detection]:
    """Return the detection in `slot`, or None if the slot is empty / unusable."""
    prefix = f"target_{slot}_"
    if not parse_bool(row.get(prefix + "valid")):
        return None
    x = parse_float(row.get(prefix + "x_world_m"))
    y = parse_float(row.get(prefix + "y_world_m"))
    if x is None or y is None:
        raise ValueError("detection without position")
    z = parse_float(row.get(prefix + "z_world_m"))
    age = parse_float(row.get(prefix + "detection_age_ms"))
    return Detection(
        track_id=parse_int(row.get(prefix + "track_id")),
        armor_id=parse_int(row.get(prefix + "armor_id")),
        x=x,
        y=y,
        z=z if z is not None else math.nan,
        vx=parse_float(row.get(prefix + "velocity_x_world_mps")),
        vy=parse_float(row.get(prefix + "velocity_y_world_mps")),
        confidence=parse_float(row.get(prefix + "confidence")) or 0.0,
        visible_fraction=parse_float(row.get(prefix + "visible_fraction")),
        age_ms=age if age is not None else math.inf,   # unknown age = stale
    )


def parse_observation(row: Dict[str, str], max_targets: int) -> Observation:
    """Convert a raw CSV row into an `Observation` with conservative defaults."""
    r = _FieldReader(row)
    speed_valid = r.flag("projectile_speed_valid", False)
    speed = r.number("projectile_speed_mps")
    ammo = r.number("ammo_remaining")

    obs = Observation(
        timestamp_s=r.number("timestamp_s"),
        dt_s=r.number("dt_s"),
        time_remaining_s=r.number("match_time_remaining_s"),
        # Safety-relevant flags default to the *safe* interpretation.
        system_enabled=r.flag("system_enabled", False),
        operation_mode=r.text("operation_mode", "").upper(),
        movement_allowed=r.flag("movement_allowed", False),
        firing_allowed=r.flag("firing_allowed", False),
        emergency_stop=r.flag("emergency_stop", True),
        collision_warning=r.flag("collision_warning", True),
        system_health=r.text("system_health", "UNKNOWN").upper(),
        robot_x=r.number("robot_x_world_m"),
        robot_y=r.number("robot_y_world_m"),
        robot_yaw=r.number("robot_yaw_world_rad"),
        vel_x_body=r.number("velocity_x_body_mps", 0.0),
        vel_y_body=r.number("velocity_y_body_mps", 0.0),
        yaw_rate=r.number("angular_velocity_z_radps", 0.0),
        localization_valid=r.flag("localization_valid", False),
        localization_age_ms=r.number("localization_age_ms", 0.0),
        launcher_yaw=r.number("launcher_yaw_rad"),
        launcher_pitch=r.number("launcher_pitch_rad"),
        launcher_yaw_rate=r.number("launcher_yaw_rate_radps", 0.0),
        launcher_pitch_rate=r.number("launcher_pitch_rate_radps", 0.0),
        projectile_speed=speed if speed_valid else None,
        launcher_ready=r.flag("launcher_ready", False),
        fire_ready=r.flag("fire_ready", False),
        cooldown_remaining_s=r.number("cooldown_remaining_s", 0.0),
        ammo_remaining=int(round(ammo)) if ammo is not None else None,
        launcher_fault=r.flag("launcher_fault", True),
    )
    for slot in range(max_targets):
        try:
            detection = _parse_detection(row, slot)
        except ValueError:
            r.issues.append(f"malformed:target_{slot}")
            continue
        if detection is not None:
            obs.detections.append(detection)
    obs.issues = r.issues
    return obs
