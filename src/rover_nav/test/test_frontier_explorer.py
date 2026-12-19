"""ROS-free unit tests for rover_nav.frontier_logic."""

from pathlib import Path
import numpy as np
import yaml

from rover_nav.frontier_logic import (
    BlacklistEntry,
    find_frontier_clusters,
    has_unknown_near,
    is_blacklisted,
    record_failure,
    score_frontier,
    select_best_frontier,
)


WS_DIR = Path(__file__).resolve().parents[3]
EXPLORE_CFG = yaml.safe_load((WS_DIR / "config" / "explore.yaml").read_text(encoding="utf-8"))["frontier_explorer"]


def _make_corridor_grid(rows: int = 40, cols: int = 120) -> np.ndarray:
    """Create a 2 m x 6 m corridor (0.05 m/cell) open on the right half (unknown)."""
    grid = np.full((rows, cols), -1, dtype=np.int8)
    grid[5, 5:60] = 100
    grid[34, 5:60] = 100
    grid[5:35, 5] = 100
    grid[6:34, 6:60] = 0
    return grid


def test_find_frontier_clusters_ignores_small_clusters_and_keeps_clearance() -> None:
    grid = _make_corridor_grid()
    # Add a tiny 2-cell unknown speck inside free space (ignored with min_cluster_size=8)
    grid[20, 20:22] = -1
    clusters = find_frontier_clusters(
        grid,
        origin_x=0.0,
        origin_y=0.0,
        resolution=0.05,
        robot_xy=(1.0, 1.0),
        min_cluster_size=int(EXPLORE_CFG["min_cluster_size"]),
        min_goal_clearance_m=float(EXPLORE_CFG["min_goal_clearance_m"]),
   )
    assert len(clusters) == 1
    assert clusters[0].size_cells >= 20
    assert clusters[0].goal_clearance_m >= float(EXPLORE_CFG["min_goal_clearance_m"])
    assert 0.65 <= clusters[0].goal_xy[1] <= 1.35


def test_scoring_prefers_closer_and_respects_path_distance() -> None:
    grid = _make_corridor_grid()
    # Open a second frontier on the left at col 5
    grid[6:34, 5] = 0
    grid[6:34, 0:5] = -1
    clusters = find_frontier_clusters(
        grid,
        origin_x=0.0,
        origin_y=0.0,
        resolution=0.05,
        robot_xy=(1.5, 1.0),
        min_cluster_size=8,
   )
    assert len(clusters) == 2
    best_euclid = select_best_frontier(clusters, resolution=0.05)
    assert best_euclid is not None
    # Left frontier is closer to x=1.0 than right frontier at x=3.0
    assert best_euclid.goal_xy[0] < 1.5

    # If path distances flip (e.g. obstacle detour on left), select_best_frontier picks shorter path
    path_dists = [10.0 if c.goal_xy[0] < 1.5 else 2.5 for c in clusters]
    best_path = select_best_frontier(clusters, resolution=0.05, path_distances_m=path_dists)
    assert best_path is not None
    assert best_path.goal_xy[0] > 2.0
    assert score_frontier(best_path, 0.05, path_dist_m=2.5) < score_frontier(best_euclid, 0.05, path_dist_m=10.0)


def test_blacklist_blocks_region_after_two_failures() -> None:
    bl: list[BlacklistEntry] = []
    assert not is_blacklisted(3.0, 1.0, bl, radius_m=0.85, max_failures=2)
    record_failure(3.0, 1.0, bl, radius_m=0.85)
    assert not is_blacklisted(3.0, 1.0, bl, radius_m=0.85, max_failures=2)
    record_failure(3.2, 1.1, bl, radius_m=0.85)
    assert is_blacklisted(3.0, 1.0, bl, radius_m=0.85, max_failures=2)
    assert not is_blacklisted(5.0, 1.0, bl, radius_m=0.85, max_failures=2)

    grid = _make_corridor_grid()
    before = find_frontier_clusters(grid, 0.0, 0.0, 0.05, (1.0, 1.0))
    assert len(before) == 1
    gx, gy = before[0].goal_xy
    bl2: list[BlacklistEntry] = []
    record_failure(gx, gy, bl2, radius_m=0.85)
    record_failure(gx, gy, bl2, radius_m=0.85)
    after = find_frontier_clusters(grid, 0.0, 0.0, 0.05, (1.0, 1.0), blacklist=bl2, blacklist_radius_m=0.85, max_goal_failures=2)
    assert after == []


def test_has_unknown_near() -> None:
    grid = _make_corridor_grid()
    assert has_unknown_near(grid, 0.0, 0.0, 0.05, (2.90, 1.0), radius_m=0.5)
    assert not has_unknown_near(grid, 0.0, 0.0, 0.05, (1.50, 1.0), radius_m=0.4)


def test_no_ground_truth_in_explorer_sources() -> None:
    """Prove ZERO ground-truth references exist in frontier explorer logic or node."""
    for fname in ("frontier_logic.py", "frontier_explorer_node.py"):
        text = (WS_DIR / "src" / "rover_nav" / "rover_nav" / fname).read_text(encoding="utf-8").lower()
        assert "ground_truth" not in text, f"Found ground_truth in {fname}"
        assert "gt_pose" not in text and "gt_x" not in text and "gt_y" not in text, f"Found GT var in {fname}"
