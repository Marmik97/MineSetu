"""Frontier-based exploration on an occupancy grid.

A frontier is a free cell that touches unknown space. Neighbouring frontier
cells are grouped into clusters; each cluster gives one candidate goal. The
explorer picks the best-scoring candidate, sends it to the route planner, and blacklists
goals that fail so the robot never loops on an unreachable spot.

Grid convention (nav_msgs/OccupancyGrid): -1 unknown, 0..100 occupancy.
Row index = y, column index = x. World = origin + (col, row) * resolution.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, List, Optional, Tuple

import cv2
import numpy as np

UNKNOWN = -1
OCC_THRESH = 50  # cells >= this are obstacles


@dataclass
class GridInfo:
    resolution: float      # metres per cell
    origin_x: float        # world x of cell (0, 0)
    origin_y: float
    width: int
    height: int

    def world_to_cell(self, x: float, y: float) -> Tuple[int, int]:
        return (int((y - self.origin_y) / self.resolution),
                int((x - self.origin_x) / self.resolution))

    def cell_to_world(self, row: float, col: float) -> Tuple[float, float]:
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)


@dataclass
class Frontier:
    size: int                  # number of frontier cells
    centroid: Tuple[float, float]   # world xy
    goal: Tuple[float, float]       # reachable world xy to drive to
    distance: float = 0.0
    score: float = 0.0


def classify(grid: np.ndarray):
    free = (grid >= 0) & (grid < OCC_THRESH)
    occ = grid >= OCC_THRESH
    unknown = grid == UNKNOWN
    return free, occ, unknown


def frontier_mask(grid: np.ndarray) -> np.ndarray:
    free, _, unknown = classify(grid)
    k = np.ones((3, 3), np.uint8)
    near_unknown = cv2.dilate(unknown.astype(np.uint8), k) > 0
    return free & near_unknown


def find_frontiers(grid: np.ndarray, info: GridInfo, robot_xy: Tuple[float, float],
                   min_size_m: float = 0.3, clearance_m: float = 0.25,
                   blacklist: Iterable[Tuple[float, float]] = (),
                   blacklist_radius_m: float = 0.5,
                   size_weight: float = 1.0, distance_weight: float = 1.0) -> List[Frontier]:
    """Return candidate frontiers, best first."""
    free, occ, _ = classify(grid)
    fmask = frontier_mask(grid).astype(np.uint8)
    if not fmask.any():
        return []

    # Distance (in cells) from every cell to the nearest obstacle -> goal clearance.
    not_occ = (~occ).astype(np.uint8)
    dist_to_occ = cv2.distanceTransform(not_occ, cv2.DIST_L2, 5)
    clearance_cells = clearance_m / info.resolution
    safe_free = free & (dist_to_occ >= clearance_cells)

    n, labels, stats, cents = cv2.connectedComponentsWithStats(fmask, connectivity=8)
    min_cells = max(1, int(min_size_m / info.resolution))
    rr, rc = info.world_to_cell(*robot_xy)
    out: List[Frontier] = []
    bl = list(blacklist)

    safe_rows, safe_cols = np.nonzero(safe_free)
    if safe_rows.size == 0:
        return []

    for i in range(1, n):
        size = int(stats[i, cv2.CC_STAT_AREA])
        if size < min_cells:
            continue
        ccol, crow = cents[i]
        # Goal: safe free cell nearest the cluster centroid (within 1.5 m window).
        win = int(1.5 / info.resolution)
        sel = (np.abs(safe_rows - crow) <= win) & (np.abs(safe_cols - ccol) <= win)
        if not sel.any():
            continue
        r_c, c_c = safe_rows[sel], safe_cols[sel]
        j = int(np.argmin((r_c - crow) ** 2 + (c_c - ccol) ** 2))
        goal = info.cell_to_world(r_c[j], c_c[j])
        if any(math.dist(goal, b) < blacklist_radius_m for b in bl):
            continue
        cent_w = info.cell_to_world(crow, ccol)
        d = math.dist(goal, robot_xy)
        size_m = size * info.resolution
        # Prefer big, near frontiers. +0.5 avoids division blow-up at the robot.
        score = size_weight * size_m / (distance_weight * d + 0.5)
        out.append(Frontier(size, cent_w, goal, d, score))

    out.sort(key=lambda f: f.score, reverse=True)
    return out


def exploration_progress(grid: np.ndarray) -> dict:
    free, occ, unknown = classify(grid)
    known = free | occ
    return {
        "known_cells": int(known.sum()),
        "free_cells": int(free.sum()),
        "occupied_cells": int(occ.sum()),
        "frontier_cells": int(frontier_mask(grid).sum()),
    }


class FrontierExplorer:
    """Explorer state machine, used by the desk simulator. The caller feeds it maps and
    driving results; it decides the next goal and when exploration is done."""

    def __init__(self, min_size_m=0.3, clearance_m=0.25, blacklist_radius_m=0.5,
                 max_failures_per_goal=1, done_after_empty=3):
        self.min_size_m = min_size_m
        self.clearance_m = clearance_m
        self.blacklist_radius_m = blacklist_radius_m
        self.blacklist: List[Tuple[float, float]] = []
        self.current: Optional[Frontier] = None
        self.empty_rounds = 0
        self.done_after_empty = done_after_empty
        self.done = False

    def next_goal(self, grid, info, robot_xy) -> Optional[Frontier]:
        cands = find_frontiers(grid, info, robot_xy, self.min_size_m, self.clearance_m,
                               self.blacklist, self.blacklist_radius_m)
        if not cands:
            self.empty_rounds += 1
            self.done = self.empty_rounds >= self.done_after_empty
            self.current = None
            return None
        self.empty_rounds = 0
        self.current = cands[0]
        return self.current

    def report_result(self, succeeded: bool):
        if self.current is not None and not succeeded:
            self.blacklist.append(self.current.goal)
        self.current = None
