"""Offline unit tests for the 3-tier explorer progress watchdog with fake pose and action statuses."""

from __future__ import annotations

import logging
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

from action_msgs.msg import GoalStatus, GoalStatusArray
from nav2_msgs.srv import ManageLifecycleNodes
import yaml

from rover_nav.frontier_explorer_node import FrontierExplorerNode
from rover_nav.frontier_logic import BlacklistEntry, is_blacklisted, record_failure
from rover_nav.progress_watchdog import ProgressWatchdog


def _make_status_array(*statuses: int) -> GoalStatusArray:
    msg = GoalStatusArray()
    for code in statuses:
        gs = GoalStatus()
        gs.status = int(code)
        msg.status_list.append(gs)
    return msg


def test_watchdog_disabled_never_triggers() -> None:
    wd = ProgressWatchdog(enabled=False, window_s=60.0, min_dist_m=0.30)
    wd.on_new_goal(0.0, (0.0, 0.0), (5.0, 0.0))
    for t in (10.0, 60.0, 120.0, 200.0):
        assert wd.step(t, (0.0, 0.0), goal_active=True, spin_active=True, backup_active=True) == []
    assert wd.tier1_triggers == 0


def test_watchdog_normal_motion_resets_window() -> None:
    wd = ProgressWatchdog(enabled=True, window_s=60.0, min_dist_m=0.30)
    wd.on_new_goal(0.0, (0.0, 0.0), (10.0, 0.0))
    # Move 0.35 m every 40 s -> never hits 60 s < 0.30 m stall
    x = 0.0
    for step_idx in range(1, 6):
        t = step_idx * 40.0
        x += 0.35
        assert wd.step(t, (x, 0.0), goal_active=True) == []
    assert wd.tier1_triggers == 0
    assert not wd.in_recovery


def test_watchdog_tier1_cancels_and_clears_when_recoveries_idle() -> None:
    wd = ProgressWatchdog(
        enabled=True,
        window_s=60.0,
        min_dist_m=0.30,
        recovery_grace_s=10.0,
        lifecycle_grace_s=10.0,
    )
    wd.on_new_goal(10.0, (1.0, 2.0), (6.0, 2.0))
    # Small oscillation < 0.30 m does not reset anchor
    assert wd.step(40.0, (1.18, 2.05), goal_active=True) == []
    assert wd.step(69.9, (1.10, 1.95), goal_active=True) == []

    # At t = 70.0 s (60 s elapsed with < 0.30 m net motion) -> Tier 1 fires
    acts = wd.step(70.0, (1.12, 2.01), goal_active=True)
    assert acts == ["tier1_cancel_and_blacklist"]
    assert wd.tier1_triggers == 1
    assert wd.in_recovery

    # Before 10 s grace expires -> still waiting
    assert wd.step(75.0, (1.12, 2.01), goal_active=False, spin_active=False, backup_active=False) == []
    assert wd.in_recovery

    # At +10 s with /spin and /backup idle -> exits recovery cleanly without Tier 2
    assert wd.step(80.0, (1.12, 2.01), goal_active=False, spin_active=False, backup_active=False) == []
    assert not wd.in_recovery
    assert wd.tier2_triggers == 0
    assert wd.tier3_triggers == 0


def test_watchdog_full_escalation_tier1_tier2_tier3_with_fake_node_hooks() -> None:
    """Verify full 3-tier escalation + immediate blacklist + WARN logging + cancel-all + lifecycle reset."""
    warn_logs: list[str] = []
    spin_cancels: list[object] = []
    backup_cancels: list[object] = []
    lifecycle_cmds: list[int] = []

    class FakeCancelClient:
        def __init__(self, sink: list[object]) -> None:
            self._sink = sink

        def service_is_ready(self) -> bool:
            return True

        def call_async(self, req: object) -> MagicMock:
            self._sink.append(req)
            return MagicMock()

    class FakeLifecycleClient:
        def service_is_ready(self) -> bool:
            return True

        def call_async(self, req: ManageLifecycleNodes.Request) -> SimpleNamespace:
            lifecycle_cmds.append(int(req.command))

            def _add_done_cb(cb):
                cb(SimpleNamespace())

            return SimpleNamespace(add_done_callback=_add_done_cb)

    # Construct lightweight unbound FrontierExplorerNode harness with fake pose/status/clients
    fake_node = FrontierExplorerNode.__new__(FrontierExplorerNode)
    fake_node._watchdog = ProgressWatchdog(
        enabled=True,
        window_s=60.0,
        min_dist_m=0.30,
        recovery_grace_s=10.0,
        lifecycle_grace_s=10.0,
    )
    fake_node._blacklist = []
    fake_node._bl_radius = 0.90
    fake_node._max_failures = 2
    fake_node._failed_goals = []
    fake_node._goals_failed = 0
    fake_node._goal_handle = MagicMock()
    fake_node._goal_send_future = None
    fake_node._goal_result_future = MagicMock()
    fake_node._active_goal_xy = (8.5, -1.2)
    fake_node._spin_active = False
    fake_node._backup_active = False
    fake_node._spin_cancel_cli = FakeCancelClient(spin_cancels)
    fake_node._backup_cancel_cli = FakeCancelClient(backup_cancels)
    fake_node._lifecycle_cli = FakeLifecycleClient()

    fake_logger = MagicMock()
    fake_logger.warn.side_effect = lambda msg: warn_logs.append(str(msg))
    fake_node.get_logger = lambda: fake_logger

    # Start watching active goal at t=0
    fake_node._watchdog.on_new_goal(0.0, (2.0, 0.0), (8.5, -1.2))
    assert not fake_node._run_progress_watchdog(30.0, (2.10, 0.05))
    assert warn_logs == []

    # Tier 1 at t=60.0 s (< 0.30 m moved)
    paused = fake_node._run_progress_watchdog(60.0, (2.15, 0.05))
    assert paused is True
    assert fake_node._goals_failed == 1
    assert fake_node._active_goal_xy is None
    assert is_blacklisted(8.5, -1.2, fake_node._blacklist, 0.90, 2)
    assert len(warn_logs) == 1 and "escalation 1" in warn_logs[0]

    # Simulate /spin reporting an active goal 10 s later
    fake_node._on_spin_status(_make_status_array(GoalStatus.STATUS_EXECUTING))
    fake_node._on_backup_status(_make_status_array(GoalStatus.STATUS_SUCCEEDED))
    assert fake_node._spin_active is True
    assert fake_node._backup_active is False

    # Tier 2 at t=70.0 s (+10 s): sends cancel-all to /spin
    paused = fake_node._run_progress_watchdog(70.0, (2.15, 0.05))
    assert paused is True
    assert len(spin_cancels) == 1
    assert len(backup_cancels) == 0
    assert len(warn_logs) == 2 and "escalation 2" in warn_logs[1]

    # Still stuck at t=80.0 s (+10 s after cancel-all) -> Tier 3 resets and restarts lifecycle manager
    fake_node._run_progress_watchdog(80.0, (2.16, 0.05))
    assert len(warn_logs) == 3 and "escalation 3" in warn_logs[2]
    assert lifecycle_cmds == [
        int(ManageLifecycleNodes.Request.RESET),
        int(ManageLifecycleNodes.Request.STARTUP),
    ]


def test_hw_explore_yaml_enables_watchdog_while_sim_yaml_keeps_default_off() -> None:
    ws_dir = Path(__file__).resolve().parents[3]
    sim_cfg = yaml.safe_load((ws_dir / "config" / "explore.yaml").read_text(encoding="utf-8"))["frontier_explorer"]
    hw_cfg = yaml.safe_load((ws_dir / "config" / "hw" / "explore_hw.yaml").read_text(encoding="utf-8"))["frontier_explorer"]
    assert bool(sim_cfg.get("progress_watchdog_enabled", False)) is False
    assert bool(hw_cfg.get("progress_watchdog_enabled", False)) is True
    assert float(hw_cfg["watchdog_window_s"]) == 60.0
    assert float(hw_cfg["watchdog_min_dist_m"]) == 0.30
