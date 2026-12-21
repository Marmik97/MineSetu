"""Pure-pursuit path tracking and reactive collision guarding.

Both pieces are plain Python, used by scripts/desk_sim.py. The real rover is driven by hand
and uses neither. What each one is for:

  * `PurePursuit` is a path-TRACKING controller: given a path and the current
    pose, it returns the (v, w) that keeps the robot converging on the path.
    It lets the desk
    simulation drive like a real differential-drive base (step by step,
    with a wheel base and speed limits) instead of teleporting along raw A*
    waypoints.

  * `CollisionGuard` is a separate, reactive safety layer. It does NOT plan
    anything -- it only looks at the live range scan and scales or zeroes
    whatever forward speed it's handed. That makes it independent of
    whichever source produced the command (a person, or this sim's own
    pure-pursuit output): it catches an obstacle the map doesn't know about
    yet (a fresh rockfall mid-mission, dust-out, a costmap that hasn't
    updated), not just ones that were already planned around. It is a
    software-only safety net -- a true independent layer would still live on
    separate hardware (e.g. its own MCU), which this project doesn't have.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

Point = Tuple[float, float]


@dataclass
class PurePursuit:
    """Pure-pursuit controller for a differential-drive base.

    Call `set_path` once per new path (map-frame (x, y) waypoints), then
    `step` every control tick with the current pose.
    """
    lookahead_m: float = 0.5
    min_lookahead_m: float = 0.3
    max_lookahead_m: float = 1.2
    lookahead_gain: float = 0.3        # lookahead grows with speed: Ld = base + gain*|v|
    max_linear_mps: float = 0.35
    max_angular_rps: float = 1.2
    goal_tolerance_m: float = 0.15
    turn_in_place_deg: float = 80.0    # if the target is further off-heading than this, rotate first

    _path: List[Point] = field(default_factory=list)
    _idx: int = 0

    def set_path(self, path: Sequence[Point]) -> None:
        self._path = [(float(p[0]), float(p[1])) for p in path]
        self._idx = 0

    @property
    def done(self) -> bool:
        return not self._path or self._idx >= len(self._path)

    def _lookahead_dist(self, v_prev: float) -> float:
        return min(self.max_lookahead_m, max(self.min_lookahead_m,
                                             self.lookahead_m + self.lookahead_gain * abs(v_prev)))

    def _lookahead_point(self, x: float, y: float, v_prev: float) -> Optional[Point]:
        if not self._path:
            return None
        ld = self._lookahead_dist(v_prev)
        while self._idx < len(self._path) - 1 and math.hypot(
                self._path[self._idx][0] - x, self._path[self._idx][1] - y) < ld:
            self._idx += 1
        return self._path[self._idx]

    def step(self, x: float, y: float, yaw: float, v_prev: float = 0.0) -> Tuple[float, float]:
        """One control step. Returns (linear_v, angular_w); (0, 0) once done."""
        if self.done:
            return 0.0, 0.0
        gx, gy = self._path[-1]
        if math.hypot(gx - x, gy - y) < self.goal_tolerance_m:
            self._idx = len(self._path)
            return 0.0, 0.0
        target = self._lookahead_point(x, y, v_prev)
        if target is None:
            return 0.0, 0.0
        tx, ty = target
        dx, dy = tx - x, ty - y
        ld = max(0.05, math.hypot(dx, dy))
        alpha = math.atan2(dy, dx) - yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        if abs(alpha) > math.radians(self.turn_in_place_deg):
            return 0.0, math.copysign(self.max_angular_rps * 0.5, alpha)
        curvature = 2.0 * math.sin(alpha) / ld
        v = self.max_linear_mps * max(0.25, 1.0 - abs(alpha) / (math.pi / 2))
        w = max(-self.max_angular_rps, min(self.max_angular_rps, v * curvature))
        return v, w


@dataclass
class CollisionGuard:
    """Reactive forward-speed limiter from a live range scan.

    `ranges`/`angles` are same-length sequences (a range scan: angle in the
    robot/laser frame, range in metres; None/inf/too-close-to-be-real entries
    are ignored). Only a forward cone is checked -- turning and reversing are
    left alone, so the robot can always steer or back away from what it just
    stopped in front of.
    """
    stop_dist_m: float = 0.25
    slow_dist_m: float = 0.8
    cone_half_deg: float = 35.0
    min_valid_m: float = 0.05

    def closest_ahead(self, ranges: Sequence[Optional[float]], angles: Sequence[float]) -> Optional[float]:
        half = math.radians(self.cone_half_deg)
        best = None
        for r, a in zip(ranges, angles):
            if r is None or not math.isfinite(r) or r < self.min_valid_m:
                continue
            aa = math.atan2(math.sin(a), math.cos(a))
            if abs(aa) <= half and (best is None or r < best):
                best = r
        return best

    def limit(self, v: float, w: float, ranges: Sequence[Optional[float]],
             angles: Sequence[float]) -> Tuple[float, float, bool]:
        """Returns (v_safe, w, blocked). Only v > 0 (forward) is ever reduced."""
        if v <= 0:
            return v, w, False
        d = self.closest_ahead(ranges, angles)
        if d is None:
            return v, w, False
        if d <= self.stop_dist_m:
            return 0.0, w, True
        if d < self.slow_dist_m:
            scale = (d - self.stop_dist_m) / (self.slow_dist_m - self.stop_dist_m)
            return v * max(0.0, min(1.0, scale)), w, False
        return v, w, False
