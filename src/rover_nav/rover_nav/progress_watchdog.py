"""Three-tier progress watchdog state machine for autonomous frontier exploration (zero ROS imports).

Escalation ladder when enabled:
  1. Tier 1: Robot moves < min_dist_m (0.30 m) over window_s (60.0 s) while a goal is active
     -> cancel active NavigateToPose goal and immediately blacklist the frontier.
  2. Tier 2: recovery_grace_s (10.0 s) after Tier 1, if /spin or /backup action servers still report
     an active goal -> send cancel-all to those recovery action servers.
  3. Tier 3: lifecycle_grace_s (10.0 s) after Tier 2, if /spin or /backup is still active or robot
     remains stuck (< min_dist_m displacement) -> reset and restart navigation lifecycle manager.
"""

from __future__ import annotations

import math


class ProgressWatchdog:
    """Pure-Python 3-tier progress watchdog for FrontierExplorerNode."""

    def __init__(
        self,
        *,
        enabled: bool = False,
        window_s: float = 60.0,
        min_dist_m: float = 0.30,
        recovery_grace_s: float = 10.0,
        lifecycle_grace_s: float = 10.0,
    ) -> None:
        self.enabled = bool(enabled)
        self.window_s = max(1.0, float(window_s))
        self.min_dist_m = max(0.01, float(min_dist_m))
        self.recovery_grace_s = max(0.5, float(recovery_grace_s))
        self.lifecycle_grace_s = max(0.5, float(lifecycle_grace_s))

        self._stage: int = 0
        self._anchor_xy: tuple[float, float] | None = None
        self._anchor_t_s: float = 0.0
        self._escalation_t_s: float = 0.0
        self._escalation_xy: tuple[float, float] | None = None
        self._watched_goal_xy: tuple[float, float] | None = None

        self.tier1_triggers: int = 0
        self.tier2_triggers: int = 0
        self.tier3_triggers: int = 0

    @property
    def stage(self) -> int:
        return self._stage

    @property
    def in_recovery(self) -> bool:
        """True while waiting on Tier 2 / Tier 3 escalation checks after a Tier 1 cancel."""
        return self.enabled and self._stage in (1, 2)

    @property
    def watched_goal_xy(self) -> tuple[float, float] | None:
        return self._watched_goal_xy

    def reset(self) -> None:
        self._stage = 0
        self._anchor_xy = None
        self._anchor_t_s = 0.0
        self._escalation_t_s = 0.0
        self._escalation_xy = None
        self._watched_goal_xy = None

    def on_new_goal(self, now_s: float, robot_xy: tuple[float, float], goal_xy: tuple[float, float]) -> None:
        if not self.enabled:
            return
        self._stage = 0
        self._anchor_xy = (float(robot_xy[0]), float(robot_xy[1]))
        self._anchor_t_s = float(now_s)
        self._watched_goal_xy = (float(goal_xy[0]), float(goal_xy[1]))

    def on_goal_cleared(self) -> None:
        if self._stage == 0:
            self._anchor_xy = None
            self._watched_goal_xy = None

    def step(
        self,
        now_s: float,
        robot_xy: tuple[float, float],
        *,
        goal_active: bool,
        spin_active: bool = False,
        backup_active: bool = False,
        force_still_stuck: bool = False,
    ) -> list[str]:
        """Evaluate watchdog at timestamp now_s and return triggered escalation action tokens."""
        if not self.enabled:
            return []

        rx, ry = float(robot_xy[0]), float(robot_xy[1])
        t = float(now_s)

        if self._stage == 0:
            if not goal_active:
                self._anchor_xy = None
                return []
            if self._anchor_xy is None:
                self._anchor_xy = (rx, ry)
                self._anchor_t_s = t
                return []

            moved = math.hypot(rx - self._anchor_xy[0], ry - self._anchor_xy[1])
            if moved >= self.min_dist_m:
                self._anchor_xy = (rx, ry)
                self._anchor_t_s = t
                return []

            if (t - self._anchor_t_s) >= self.window_s:
                self._stage = 1
                self._escalation_t_s = t
                self._escalation_xy = (rx, ry)
                self.tier1_triggers += 1
                return ["tier1_cancel_and_blacklist"]
            return []

        if self._stage == 1:
            if (t - self._escalation_t_s) < self.recovery_grace_s:
                return []
            if spin_active or backup_active:
                self._stage = 2
                self._escalation_t_s = t
                self._escalation_xy = (rx, ry)
                self.tier2_triggers += 1
                return ["tier2_cancel_recoveries"]
            # Recovery servers idle — clear escalation and allow normal frontier selection
            self.reset()
            return []

        if self._stage == 2:
            moved_since_t2 = (
                0.0
                if self._escalation_xy is None
                else math.hypot(rx - self._escalation_xy[0], ry - self._escalation_xy[1])
            )
            if not spin_active and not backup_active and not force_still_stuck and moved_since_t2 >= self.min_dist_m:
                self.reset()
                return []
            if (t - self._escalation_t_s) < self.lifecycle_grace_s:
                return []

            still_stuck = spin_active or backup_active or force_still_stuck or (moved_since_t2 < self.min_dist_m)
            self.reset()
            if still_stuck:
                self.tier3_triggers += 1
                return ["tier3_reset_lifecycle"]
            return []

        return []
