"""Configuration: the organisers' interface limits plus our own tuning parameters.

* The *interface* config (interface_config.json) is supplied on the command line
  and holds the published mechanical / operational limits. If it cannot be read,
  the published v1.0.0 values below are used so the controller still produces a
  safe, valid command file.
* The *controller* parameters (controller_config.json) hold our tuning values.
  Every key has a built-in default; the JSON file only needs to contain the keys
  being changed. Unknown keys are reported so typos are not silently ignored.
"""
from __future__ import annotations

import copy
import json
import sys
from typing import Any, Dict, List, Optional

# Published interface limits (interface_config.json, benchmark_version 1.0.0).
DEFAULT_INTERFACE: Dict[str, Any] = {
    "observation_rate_hz": 20,
    "max_targets": 4,
    "field": {"x_min_m": -8.0, "x_max_m": 8.0, "y_min_m": -5.0, "y_max_m": 5.0},
    "drivetrain": {
        "max_velocity_x_mps": 3.0,
        "max_velocity_y_mps": 3.0,
        "max_planar_speed_mps": 3.5,
        "max_angular_velocity_radps": 6.0,
        "max_linear_acceleration_mps2": 5.0,
        "max_angular_acceleration_radps2": 10.0,
    },
    "launcher": {
        "yaw_min_rad": -2.8,
        "yaw_max_rad": 2.8,
        "pitch_min_rad": -0.15,
        "pitch_max_rad": 0.75,
        "max_yaw_rate_radps": 4.0,
        "max_pitch_rate_radps": 2.0,
        "projectile_speed_min_mps": 10.0,
        "projectile_speed_max_mps": 30.0,
        "default_projectile_speed_mps": 20.0,
        "cooldown_s": 0.5,
        "initial_ammo": 20,
    },
    "evaluation": {
        "max_detection_age_ms": 250,
        "valid_aim_error_rad": 0.06,
        "direct_hit_radius_m": 0.3,
    },
}

# Controller tuning parameters. See docs/ALGORITHM.md for the meaning of each group.
DEFAULT_PARAMS: Dict[str, Any] = {
    "perception": {
        "min_confidence": 0.5,            # reject detections below this confidence
        "min_visible_fraction": 0.4,      # reject mostly-occluded / spurious blobs
        "height_range_m": [-0.5, 3.0],    # plausible armor-plate height
        "max_abs_coordinate_m": 50.0,     # reject absurd coordinates
    },
    "tracking": {
        "position_noise_m": 0.08,         # 1-sigma detection position noise
        "velocity_noise_mps": 0.10,       # 1-sigma detection velocity noise
        "height_noise_m": 0.04,
        "accel_noise_mps2": 0.4,          # constant-velocity model process noise
        "age_noise_scale_ms": 100.0,      # measurement variance grows with detection age
        "gate_sigma": 4.0,                # innovation gate (in sigma)
        "gate_min_m": 0.6,                # innovation gate floor
        "reassociation_gate_m": 0.8,      # gate used to re-link a track whose ID changed
        "outliers_before_reinit": 3,      # consecutive gated-out hits before re-initialising
        "maneuver_velocity_jump_mps": 0.45,
        "maneuver_frames": 2,
        "confirm_hits": 3,                # hits before a track is confirmed
        "tentative_timeout_s": 0.3,       # drop unconfirmed tracks after this gap
        "track_timeout_s": 3.0,           # drop confirmed tracks after this gap
    },
    "targeting": {
        "armor_priority": [1, 2, 3, 4, 5, 6, 7, 8],   # first = highest priority
        "coast_time_s": 2.0,              # keep following a lost target this long
        "switch_margin": 0.25,            # hysteresis for same-priority switches
    },
    "drivetrain": {
        "standoff_m": 4.0,                # preferred engagement range
        "range_gain": 0.45,
        "max_range_speed_mps": 1.5,
        "lateral_gain": 1.2,
        "max_lateral_speed_mps": 1.0,
        "yaw_gain": 1.1,
        "max_yaw_rate_radps": 1.4,
        "search_yaw_rate_radps": 0.6,
        "collision_max_forward_mps": 0.15, # collision warning: creep forward at most this fast
        "collision_max_speed_mps": 0.95,   # ... and at most this fast overall
        "boundary_margin_m": 0.6,          # block motion toward a wall closer than this
        "outside_field_band_m": 0.1,       # "outside the field" only beyond this (pose noise)
        "degraded_speed_scale": 0.5,
        "limit_safety_factor": 0.98,      # stay just inside the published limits
        "max_dt_s": 0.2,
    },
    "launcher": {
        "aim_model": "line_of_sight",     # "line_of_sight" or "ballistic"
        "gravity_mps2": 9.81,
        "max_drop_m": 0.15,               # speed choice: keep drop below this
        "max_flight_time_s": 0.25,        # speed choice: keep flight time below this
        "speed_slew_mps_per_s": 20.0,
        "max_dt_s": 0.2,
    },
    "fire_control": {
        "max_detection_age_ms": 100,      # stricter than the published stale limit
        "max_alignment_error_rad": 0.035, # launcher feedback vs. command
        "max_aim_uncertainty_rad": 0.025, # 2-sigma estimate uncertainty
        "max_launcher_rate_radps": 1.5,
        "max_robot_yaw_rate_radps": 1.0,
        "min_engagement_range_m": 0.5,
        "max_engagement_range_m": 10.0,
        "cooldown_margin_s": 0.05,
        "ammo_pacing": True,
        "pacing_factor": 1.0,
    },
    "safety": {
        "disabled_modes": ["DISABLED", "ESTOP", "EMERGENCY_STOP", "SAFE_STOP", "STOPPED", "FAULT"],
        "max_localization_age_ms": 200,
        "max_dead_reckoning_s": 0.5,
    },
}


def deep_merge(base: Dict[str, Any], override: Dict[str, Any], path: str = "",
               unknown: Optional[List[str]] = None) -> Dict[str, Any]:
    """Return a copy of `base` with `override` merged in (recursively)."""
    merged = copy.deepcopy(base)
    for key, value in override.items():
        if key.startswith("_"):          # allow "_comment" keys in JSON
            continue
        if key not in merged and unknown is not None:
            unknown.append(path + key)
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = deep_merge(merged[key], value, path + key + ".", unknown)
        else:
            merged[key] = value
    return merged


def load_interface(path: Optional[str]) -> Dict[str, Any]:
    """Load interface_config.json, falling back to the published defaults."""
    if not path:
        return copy.deepcopy(DEFAULT_INTERFACE)
    try:
        with open(path, encoding="utf-8-sig") as handle:
            data = json.load(handle)
    except (OSError, ValueError) as exc:
        print(f"warning: cannot read interface config '{path}' ({exc}); "
              "using published default limits", file=sys.stderr)
        return copy.deepcopy(DEFAULT_INTERFACE)
    return deep_merge(DEFAULT_INTERFACE, data)


def load_params(path: Optional[str]) -> Dict[str, Any]:
    """Load controller tuning parameters, merged over the built-in defaults."""
    if not path:
        return copy.deepcopy(DEFAULT_PARAMS)
    try:
        with open(path, encoding="utf-8-sig") as handle:
            data = json.load(handle)
    except (OSError, ValueError) as exc:
        print(f"warning: cannot read controller config '{path}' ({exc}); "
              "using built-in defaults", file=sys.stderr)
        return copy.deepcopy(DEFAULT_PARAMS)
    unknown: List[str] = []
    params = deep_merge(DEFAULT_PARAMS, data, unknown=unknown)
    for key in unknown:
        print(f"warning: unknown controller config key '{key}'", file=sys.stderr)
    return params
