import numpy as np

from rover_core.frontiers import GridInfo
from rover_core.skeleton3d import occupancy_skeleton_segments


def test_skeleton_of_straight_corridor():
    # a 3-cell-wide, 20-cell-long open corridor surrounded by rock
    grid = np.full((10, 25), 100, np.int8)
    grid[4:7, 2:23] = 0
    info = GridInfo(0.1, 0.0, 0.0, 25, 10)
    segs = occupancy_skeleton_segments(grid, info)
    assert segs
    xs = [p[0] for seg in segs for p in seg]
    ys = [p[1] for seg in segs for p in seg]
    # a centerline running mostly along x, roughly centred in y
    assert max(xs) - min(xs) > 1.0
    assert all(0.3 < y < 0.8 for y in ys)


def test_skeleton_empty_grid_returns_nothing():
    grid = np.full((10, 10), -1, np.int8)
    info = GridInfo(0.1, 0.0, 0.0, 10, 10)
    assert occupancy_skeleton_segments(grid, info) == []


def test_skeleton_segments_are_short_and_adjacent():
    grid = np.full((10, 25), 100, np.int8)
    grid[4:7, 2:23] = 0
    info = GridInfo(0.1, 0.0, 0.0, 25, 10)
    for (x0, y0), (x1, y1) in occupancy_skeleton_segments(grid, info):
        assert abs(x0 - x1) <= 0.1 + 1e-9
        assert abs(y0 - y1) <= 0.1 + 1e-9
