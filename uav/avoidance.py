"""Monocular obstacle avoidance by comparing object size frame by frame.

A single camera can't measure distance directly, but an object the drone is
flying towards grows in the image. Two signals are used:

* **Size:** the largest detected object covers more than ``max_area_frac`` of
  the frame, so it's already close.
* **Growth (looming):** its area grew by more than ``growth_ratio`` over the
  last ``window`` frames, so the drone is closing in fast, even while the
  object is still small.

Either signal returns ``BACK_OFF``. Hysteresis (``clear_frames``) stops the
drone from oscillating at the threshold.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Optional

SAFE = "SAFE"
BACK_OFF = "BACK_OFF"


@dataclass
class AvoidanceConfig:
    max_area_frac: float = 0.50   # object covers >50% of the frame -> too close
    growth_ratio: float = 1.6     # area grew 60% within the window -> approaching fast
    window: int = 8               # frames to look back for growth
    min_area_frac: float = 0.02   # ignore tiny / far objects for the growth test
    clear_frames: int = 5         # consecutive safe frames before releasing BACK_OFF


@dataclass
class Decision:
    action: str
    reason: str
    area_frac: Optional[float]
    growth: Optional[float]


@dataclass
class ObstacleAvoider:
    cfg: AvoidanceConfig = field(default_factory=AvoidanceConfig)

    def __post_init__(self) -> None:
        self._areas: Deque[Optional[float]] = deque(maxlen=self.cfg.window + 1)
        self._backing = False
        self._safe_count = 0

    def update(self, area_frac: Optional[float]) -> Decision:
        """Feed the largest object's area as a fraction of the frame (None = nothing seen)."""
        self._areas.append(area_frac)

        growth = None
        past = self._areas[0]
        if area_frac is not None and past and len(self._areas) == self._areas.maxlen:
            growth = area_frac / past

        reason = ""
        danger = False
        if area_frac is not None and area_frac > self.cfg.max_area_frac:
            danger, reason = True, f"object fills {area_frac:.0%} of frame"
        elif (
            growth is not None
            and area_frac is not None
            and area_frac > self.cfg.min_area_frac
            and growth > self.cfg.growth_ratio
        ):
            danger, reason = True, f"object grew x{growth:.2f} in {self.cfg.window} frames"

        if danger:
            self._backing, self._safe_count = True, 0
        elif self._backing:
            self._safe_count += 1
            if self._safe_count >= self.cfg.clear_frames:
                self._backing = False
            else:
                reason = "holding until clear"

        action = BACK_OFF if self._backing else SAFE
        return Decision(action, reason or "clear", area_frac, growth)
