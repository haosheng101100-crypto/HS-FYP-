"""Recovery state and measured-progress supervision, independent of ROS transport."""
from __future__ import annotations

import math


class RecoveryWatchdog:
    """A reference heartbeat alone does not demonstrate flight progress."""
    def __init__(self, timeout_s=12.0, progress_m=0.20):
        self.timeout_s = timeout_s
        self.progress_m = progress_m
        self.status = "PLANNING"
        self.failure = None
        self.leg = None
        self.anchor = None
        self.progress_at = None

    def update_status(self, status):
        if self.failure is not None:
            return self.failure
        self.status = status
        if status in {"UNSAFE_STOP", "REPLAN_TIMEOUT"}:
            self.failure = f"SUPER recovery status {status}"
        elif status not in {"PLANNING", "TRACKING", "HOLDING_REPLAN"}:
            self.failure = f"invalid SUPER recovery status {status!r}"
        return self.failure

    def observe(self, leg, position, now, dwelling=False):
        if self.failure is not None:
            return self.failure
        if dwelling:
            self.leg = self.anchor = self.progress_at = None
            return None
        point = tuple(float(value) for value in position)
        if len(point) != 3 or not all(math.isfinite(value) for value in point):
            self.failure = "SUPER recovery received non-finite measured position"
        elif leg != self.leg or self.anchor is None:
            self.leg, self.anchor, self.progress_at = leg, point, now
        elif math.dist(point, self.anchor) >= self.progress_m:
            self.anchor, self.progress_at = point, now
        elif now - self.progress_at >= self.timeout_s:
            self.failure = f"SUPER no measured progress for {self.timeout_s:g}s on waypoint {leg + 1} ({self.status})"
        return self.failure
