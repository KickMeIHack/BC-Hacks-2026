"""Stages 3-6 - detection gating, data association and target state estimation.

Every target is tracked by a constant-velocity Kalman filter (one 2-state
filter per world axis, which is exact for isotropic noise) plus a slowly
varying height estimate. Key behaviours:

* Quality gate: stale, low-confidence, low-visibility or implausible detections
  are rejected before they can touch a track.
* Association by track ID first, with an innovation gate so a single wild
  measurement cannot drag the estimate. Repeated gated-out hits re-initialise
  the track (the ID was genuinely re-used for something else).
* Re-association by position + armor class: if a track goes missing and an
  unknown track ID appears at its predicted position, the track keeps its
  history and adopts the new ID (handles tracker ID changes).
* Armor class by confidence-weighted majority vote, so a single misclassified
  frame does not change the track's identity.
* Detection age inflates measurement noise (old data is trusted less).
* Maneuver detection: a sustained velocity jump (e.g. a target bouncing off a
  wall) inflates velocity covariance so the filter re-converges quickly.
* Tracks coast on prediction through short occlusions and are confirmed only
  after several hits, so one-frame false detections never become targets.
"""
from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

from .observation import Detection

DEFAULT_HEIGHT_M = 0.5           # height assumed until a detection reports one
HEIGHT_PROCESS_NOISE_M = 0.01    # random-walk drift of the plate height, per sqrt(second)


class AxisFilter:
    """1-D constant-velocity Kalman filter over (position, velocity)."""

    def __init__(self, position: float, velocity: float, var_p: float, var_v: float):
        self.p = position
        self.v = velocity
        # Symmetric covariance [[a, b], [b, c]] stored as (a, b, c).
        self.a, self.b, self.c = var_p, 0.0, var_v

    def predict(self, dt: float, accel_var: float) -> None:
        a, b, c = self.a, self.b, self.c
        self.p += self.v * dt
        self.a = a + 2.0 * dt * b + dt * dt * c + accel_var * dt ** 4 / 4.0
        self.b = b + dt * c + accel_var * dt ** 3 / 2.0
        self.c = c + accel_var * dt * dt

    def update(self, z_p: float, r_p: float, z_v: Optional[float] = None,
               r_v: Optional[float] = None) -> None:
        a, b, c = self.a, self.b, self.c
        if z_v is None or r_v is None:
            s = a + r_p
            k1, k2 = a / s, b / s
            nu = z_p - self.p
            self.p += k1 * nu
            self.v += k2 * nu
            self.a, self.b, self.c = (1 - k1) * a, (1 - k1) * b, c - k2 * b
            return
        # Joint position + velocity measurement: S = P + R, K = P S^-1.
        s11, s12, s22 = a + r_p, b, c + r_v
        det = s11 * s22 - s12 * s12
        i11, i12, i22 = s22 / det, -s12 / det, s11 / det
        k11, k12 = a * i11 + b * i12, a * i12 + b * i22
        k21, k22 = b * i11 + c * i12, b * i12 + c * i22
        n1, n2 = z_p - self.p, z_v - self.v
        self.p += k11 * n1 + k12 * n2
        self.v += k21 * n1 + k22 * n2
        self.a = (1 - k11) * a - k12 * b
        self.b = (1 - k11) * b - k12 * c
        self.c = -k21 * b + (1 - k22) * c


class Track:
    """State estimate and bookkeeping for one physical target."""

    def __init__(self, uid: int, det: Detection, t: float, cfg: Dict[str, Any]):
        self.uid = uid
        self.cfg = cfg
        self.track_id = det.track_id
        self.armor_votes: Dict[int, float] = {}
        self.confidence = det.confidence
        self.hits = 0
        self.outliers = 0
        self.maneuver_frames = 0
        self.detection: Optional[Detection] = None   # detection used this frame
        self.id_seen_this_frame = False
        self._initialise(det, t)

    # ----------------------------------------------------------------- state
    def _initialise(self, det: Detection, t: float) -> None:
        r_p, r_v, r_z = self._noise(det)
        if det.vx is not None and det.vy is not None:
            vx, vy, var_v = det.vx, det.vy, r_v
        else:                       # no (complete) velocity: start at rest, uncertain
            vx, vy, var_v = 0.0, 0.0, 1.0
        self.fx = AxisFilter(det.x, vx, r_p, var_v)
        self.fy = AxisFilter(det.y, vy, r_p, var_v)
        if math.isfinite(det.z):
            self.z, self.z_var = det.z, r_z
        else:
            self.z, self.z_var = DEFAULT_HEIGHT_M, 0.25 ** 2
        self.t = t
        self.last_update_t = t
        self.hits = 1
        self.outliers = 0
        self.maneuver_frames = 0
        self.detection = det
        self._vote(det)

    @property
    def x(self) -> float:
        return self.fx.p

    @property
    def y(self) -> float:
        return self.fy.p

    @property
    def vx(self) -> float:
        return self.fx.v

    @property
    def vy(self) -> float:
        return self.fy.v

    @property
    def position_sigma(self) -> float:
        return math.sqrt(max(self.fx.a, self.fy.a, 0.0))

    @property
    def armor_id(self) -> Optional[int]:
        if not self.armor_votes:
            return None
        return max(self.armor_votes.items(), key=lambda kv: kv[1])[0]

    @property
    def confirmed(self) -> bool:
        return self.hits >= int(self.cfg["confirm_hits"])

    def time_since_update(self, t: float) -> float:
        return t - self.last_update_t

    # ------------------------------------------------------------ filtering
    def _noise(self, det: Detection):
        cfg = self.cfg
        age = det.age_ms if math.isfinite(det.age_ms) else 0.0
        scale = 1.0 + max(0.0, age) / float(cfg["age_noise_scale_ms"])
        return ((cfg["position_noise_m"] * scale) ** 2,
                (cfg["velocity_noise_mps"] * scale) ** 2,
                (cfg["height_noise_m"] * scale) ** 2)

    def _vote(self, det: Detection) -> None:
        if det.armor_id is not None:
            self.armor_votes[det.armor_id] = (self.armor_votes.get(det.armor_id, 0.0)
                                              + max(det.confidence, 0.05))

    def predict(self, t: float) -> None:
        dt = t - self.t
        if dt <= 0.0:
            return
        q = self.cfg["accel_noise_mps2"] ** 2
        self.fx.predict(dt, q)
        self.fy.predict(dt, q)
        self.z_var += HEIGHT_PROCESS_NOISE_M ** 2 * dt
        self.t = t

    def innovation_ok(self, det: Detection) -> bool:
        """Innovation gate on position."""
        r_p, _, _ = self._noise(det)
        sigma = math.sqrt(max(self.fx.a, self.fy.a) + r_p)
        gate = max(float(self.cfg["gate_min_m"]), float(self.cfg["gate_sigma"]) * sigma)
        return math.hypot(det.x - self.x, det.y - self.y) <= gate

    def update(self, det: Detection, t: float) -> None:
        r_p, r_v, r_z = self._noise(det)
        has_velocity = det.vx is not None and det.vy is not None
        if has_velocity:
            jump = math.hypot(det.vx - self.vx, det.vy - self.vy)
            self.maneuver_frames = (self.maneuver_frames + 1
                                    if jump > self.cfg["maneuver_velocity_jump_mps"] else 0)
            if self.maneuver_frames >= int(self.cfg["maneuver_frames"]):
                # Target changed velocity abruptly: open the velocity covariance.
                self.fx.c += jump * jump
                self.fy.c += jump * jump
                self.maneuver_frames = 0
        self.fx.update(det.x, r_p, det.vx if has_velocity else None, r_v)
        self.fy.update(det.y, r_p, det.vy if has_velocity else None, r_v)
        if math.isfinite(det.z):
            k = self.z_var / (self.z_var + r_z)
            self.z += k * (det.z - self.z)
            self.z_var *= (1.0 - k)
        self.confidence = 0.8 * self.confidence + 0.2 * det.confidence
        self.hits += 1
        self.outliers = 0
        self.last_update_t = t
        self.detection = det
        self._vote(det)

    def register_outlier(self, det: Detection, t: float) -> None:
        """Count a gated-out measurement; re-initialise on `det` after repeated outliers."""
        self.outliers += 1
        if self.outliers >= int(self.cfg["outliers_before_reinit"]):
            self.armor_votes = {}
            self._initialise(det, t)


@dataclass
class TrackingReport:
    """Per-frame perception statistics, for diagnostics."""
    accepted: int = 0
    rejected: Counter = field(default_factory=Counter)
    reassociated: int = 0
    outliers: int = 0


class TrackManager:
    def __init__(self, params: Dict[str, Any], max_detection_age_ms: float):
        self.cfg = params["tracking"]
        self.perception = params["perception"]
        self.max_age_ms = float(max_detection_age_ms)
        self.reset()

    def reset(self) -> None:
        self.tracks: List[Track] = []
        self._next_uid = 1

    # ------------------------------------------------------------- gating
    def _rejection_reason(self, det: Detection) -> Optional[str]:
        g = self.perception
        if not (det.age_ms <= self.max_age_ms):
            return "stale"
        if det.confidence < g["min_confidence"]:
            return "low_confidence"
        if det.visible_fraction is not None and det.visible_fraction < g["min_visible_fraction"]:
            return "low_visibility"
        limit = g["max_abs_coordinate_m"]
        if abs(det.x) > limit or abs(det.y) > limit:
            return "implausible_position"
        z_lo, z_hi = g["height_range_m"]
        if math.isfinite(det.z) and not (z_lo <= det.z <= z_hi):
            return "implausible_height"
        return None

    # ------------------------------------------------------------ main step
    def step(self, t: float, detections: List[Detection]) -> TrackingReport:
        report = TrackingReport()
        for track in self.tracks:
            track.predict(t)
            track.detection = None
            track.id_seen_this_frame = False

        # 1. quality gate + de-duplicate repeated track IDs (keep best confidence)
        by_id: Dict[int, Detection] = {}
        unmatched: List[Detection] = []
        for det in detections:
            reason = self._rejection_reason(det)
            if reason:
                report.rejected[reason] += 1
                continue
            report.accepted += 1
            if det.track_id is None:
                unmatched.append(det)
            elif det.track_id in by_id:
                report.rejected["duplicate"] += 1
                if det.confidence > by_id[det.track_id].confidence:
                    by_id[det.track_id] = det
            else:
                by_id[det.track_id] = det

        # 2. associate by track ID (with innovation gate)
        index = {track.track_id: track for track in self.tracks if track.track_id is not None}
        for track_id, det in by_id.items():
            track = index.get(track_id)
            if track is None:
                unmatched.append(det)
                continue
            track.id_seen_this_frame = True
            if track.innovation_ok(det):
                track.update(det, t)
            else:
                report.outliers += 1
                track.register_outlier(det, t)

        # 3. re-associate unknown IDs to missing tracks by position + armor class
        for det in sorted(unmatched, key=lambda d: -d.confidence):
            track = self._reassociation_candidate(det)
            if track is not None:
                track.track_id = det.track_id if det.track_id is not None else track.track_id
                track.update(det, t)
                report.reassociated += 1
            else:
                self.tracks.append(Track(self._next_uid, det, t, self.cfg))
                self._next_uid += 1

        # 4. prune tracks that have not been seen for too long
        self.tracks = [tr for tr in self.tracks if not self._expired(tr, t)]
        return report

    def _reassociation_candidate(self, det: Detection) -> Optional[Track]:
        best, best_dist = None, math.inf
        for track in self.tracks:
            if track.detection is not None or track.id_seen_this_frame or not track.confirmed:
                continue
            if (det.armor_id is not None and track.armor_id is not None
                    and det.armor_id != track.armor_id):
                continue
            sigma = math.sqrt(max(track.fx.a, track.fy.a))
            gate = max(float(self.cfg["reassociation_gate_m"]),
                       float(self.cfg["gate_sigma"]) * sigma)
            dist = math.hypot(det.x - track.x, det.y - track.y)
            if dist <= gate and dist < best_dist:
                best, best_dist = track, dist
        return best

    def _expired(self, track: Track, t: float) -> bool:
        gap = track.time_since_update(t)
        if track.confirmed:
            return gap > self.cfg["track_timeout_s"]
        return gap > self.cfg["tentative_timeout_s"]
