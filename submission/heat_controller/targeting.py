"""Stage 5 - target selection.

Candidates are tracks seen within the coast window. They are ranked by:

1. armor priority (configurable list; the track's armor class comes from a
   majority vote, so one misclassified frame cannot change the ranking),
2. confirmed tracks before tentative ones,
3. a quality score (confidence, freshness, distance).

Hysteresis keeps the selection stable: the current target is kept through
short occlusions (coasting on the filter prediction), a same-priority
challenger must beat it by `switch_margin`, and a higher-priority challenger
must be confirmed before the controller switches to it.
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional

from .pose import Pose
from .tracking import Track


class TargetSelector:
    def __init__(self, params: Dict[str, Any]):
        cfg = params["targeting"]
        self.priority = [int(a) for a in cfg["armor_priority"]]
        self.coast_time_s = float(cfg["coast_time_s"])
        self.switch_margin = float(cfg["switch_margin"])
        self.reset()

    def reset(self) -> None:
        self.current_uid: Optional[int] = None

    def rank(self, track: Track) -> int:
        armor = track.armor_id
        return self.priority.index(armor) if armor in self.priority else len(self.priority)

    def quality(self, track: Track, t: float, pose: Optional[Pose]) -> float:
        gap = track.time_since_update(t)
        freshness = 1.0 if track.detection is not None else max(0.0, 1.0 - gap / self.coast_time_s)
        closeness = 0.5
        if pose is not None:
            closeness = 1.0 / (1.0 + math.hypot(track.x - pose.x, track.y - pose.y) / 5.0)
        return 0.5 * track.confidence + 0.3 * freshness + 0.2 * closeness

    def select(self, tracks: List[Track], t: float, pose: Optional[Pose]) -> Optional[Track]:
        eligible = [tr for tr in tracks if tr.time_since_update(t) <= self.coast_time_s]
        if not eligible:
            self.current_uid = None
            return None

        def key(track: Track):
            return (self.rank(track), not track.confirmed, -self.quality(track, t, pose))

        best = min(eligible, key=key)
        current = next((tr for tr in eligible if tr.uid == self.current_uid), None)
        choice = best
        if current is not None and best is not current:
            if self.rank(best) < self.rank(current):
                # Higher-priority target: switch once it is confirmed.
                choice = best if best.confirmed else current
            elif (self.quality(best, t, pose) < self.quality(current, t, pose) + self.switch_margin
                  and (current.confirmed or not best.confirmed)):
                choice = current
        self.current_uid = choice.uid
        return choice
