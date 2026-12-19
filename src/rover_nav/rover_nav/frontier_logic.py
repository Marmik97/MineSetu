"""Pure-logic core for autonomous frontier exploration (zero ROS imports, no ground truth).

Operates solely on standard occupancy grid arrays (int8: -1 unknown, 0..100 occupancy),
robot pose in the map frame, and blacklist state.
"""

from collections import deque
from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt


STRUCT_4 = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=bool)


@dataclass(frozen=True)
class FrontierCluster:
    """A clustered frontier with its safe navigation goal in map coordinates."""

    size_cells: int
    centroid_xy: tuple[float, float]
    goal_xy: tuple[float, float]
    goal_clearance_m: float
    euclid_dist_m: float


@dataclass
class BlacklistEntry:
    """Tracks repeated failures near a goal coordinate."""

    x: float
    y: float
    failures: int = 1


def grid_to_world(row: float, col: float, origin_x: float, origin_y: float, resolution: float) -> tuple[float, float]:
    """Convert ROS OccupancyGrid (row, col) to map-frame (x, y).

    Note: ROS OccupancyGrid stores row 0 at y = origin_y (bottom row, increasing +y with row).
    """
    return (origin_x + (col + 0.5) * resolution, origin_y + (row + 0.5) * resolution)


def world_to_grid(x: float, y: float, origin_x: float, origin_y: float, resolution: float) -> tuple[int, int]:
    """Convert map-frame (x, y) to ROS OccupancyGrid (row, col)."""
    col = int(math.floor((x - origin_x) / resolution))
    row = int(math.floor((y - origin_y) / resolution))
    return row, col


def is_blacklisted(
    x: float,
    y: float,
    blacklist: Sequence[BlacklistEntry],
    radius_m: float,
    max_failures: int,
) -> bool:
    """Return True if (x, y) lies within radius_m of any entry with failures >= max_failures."""
    r2 = radius_m * radius_m
    for entry in blacklist:
        if entry.failures >= max_failures:
            dx = x - entry.x
            dy = y - entry.y
            if dx * dx + dy * dy <= r2:
                return True
    return False


def record_failure(
    x: float,
    y: float,
    blacklist: list[BlacklistEntry],
    radius_m: float,
) -> int:
    """Increment failure count for an existing nearby entry or create a new one. Returns new count."""
    r2 = radius_m * radius_m
    for entry in blacklist:
        dx = x - entry.x
        dy = y - entry.y
        if dx * dx + dy * dy <= r2:
            entry.failures += 1
            return entry.failures
    blacklist.append(BlacklistEntry(x=float(x), y=float(y), failures=1))
    return 1


def find_frontier_clusters(
    grid: np.ndarray,
    origin_x: float,
    origin_y: float,
    resolution: float,
    robot_xy: tuple[float, float],
    *,
    free_thresh: int = 50,
    occupied_thresh: int = 65,
    min_cluster_size: int = 8,
    min_goal_clearance_m: float = 0.42,
    goal_search_radius_m: float = 1.50,
    min_goal_dist_m: float = 0.45,
    blacklist: Sequence[BlacklistEntry] = (),
    blacklist_radius_m: float = 0.85,
    max_goal_failures: int = 2,
) -> list[FrontierCluster]:
    """Detect frontier cells (known-free adjacent to unknown), cluster (8-connected), and compute safe goals."""
    if grid.ndim != 2 or grid.size == 0:
        return []

    h, w = grid.shape
    unknown = grid < 0
    occupied = grid >= occupied_thresh
    free = (grid >= 0) & (grid < free_thresh)

    # Frontier = known-free cell 4-adjacent to unknown and NOT 4-adjacent to occupied
    # (prevents single-cell LiDAR gaps in tunnel walls from spawning fake side-wall frontiers)
    adj_unknown = binary_dilation(unknown, structure=STRUCT_4)
    adj_occupied = binary_dilation(occupied, structure=STRUCT_4)
    frontier_mask = free & adj_unknown & (~adj_occupied)
    if not np.any(frontier_mask):
        return []

    # Separate obstacle clearance (strict wall/border avoidance) and free-interior clearance
    # (keeps goals away from unmapped grazing-angle walls without discarding narrow/long corridor frontiers)
    occ_or_border = occupied.copy()
    occ_or_border[0, :] = True
    occ_or_border[-1, :] = True
    occ_or_border[:, 0] = True
    occ_or_border[:, -1] = True
    occ_clearance_m = distance_transform_edt(~occ_or_border) * resolution

    free_interior = free.copy()
    free_interior[0, :] = False
    free_interior[-1, :] = False
    free_interior[:, 0] = False
    free_interior[:, -1] = False
    free_clearance_m = distance_transform_edt(free_interior) * resolution
    clearance_m = np.minimum(occ_clearance_m, free_clearance_m)

    # 8-connected BFS clustering
    visited = np.zeros((h, w), dtype=bool)
    ys, xs = np.nonzero(frontier_mask)
    raw_clusters: list[list[tuple[int, int]]] = []

    for r0, c0 in zip(ys.tolist(), xs.tolist()):
        if visited[r0, c0]:
            continue
        q: deque[tuple[int, int]] = deque([(r0, c0)])
        visited[r0, c0] = True
        comp: list[tuple[int, int]] = []
        while q:
            r, c = q.popleft()
            comp.append((r, c))
            for dr in (-1, 0, 1):
                nr = r + dr
                if nr < 0 or nr >= h:
                    continue
                for dc in (-1, 0, 1):
                    if dr == 0 and dc == 0:
                        continue
                    nc = c + dc
                    if 0 <= nc < w and frontier_mask[nr, nc] and not visited[nr, nc]:
                        visited[nr, nc] = True
                        q.append((nr, nc))
        if len(comp) >= min_cluster_size:
            raw_clusters.append(comp)

    if not raw_clusters:
        return []

    search_cells = max(1, int(math.ceil(goal_search_radius_m / resolution)))
    rx, ry = robot_xy
    clusters: list[FrontierCluster] = []

    for comp in raw_clusters:
        arr = np.asarray(comp, dtype=np.float64)
        mean_r = float(np.mean(arr[:, 0]))
        mean_c = float(np.mean(arr[:, 1]))
        cx, cy = grid_to_world(mean_r, mean_c, origin_x, origin_y, resolution)

        # Find nearest safe known-free cell around centroid (expanding window if cluster is elongated)
        cr_i = int(round(mean_r))
        cc_i = int(round(mean_c))
        chosen_rc: tuple[int, int] | None = None
        for rad_cells, occ_min, free_min in (
            (search_cells, min_goal_clearance_m, 0.25),
            (search_cells * 2, max(0.32, min_goal_clearance_m - 0.08), 0.20),
            (search_cells * 3, 0.30, 0.15),
       ):
            r_lo = max(0, cr_i - rad_cells)
            r_hi = min(h, cr_i + rad_cells + 1)
            c_lo = max(0, cc_i - rad_cells)
            c_hi = min(w, cc_i + rad_cells + 1)
            sub_safe = (
                free[r_lo:r_hi, c_lo:c_hi]
                & (occ_clearance_m[r_lo:r_hi, c_lo:c_hi] >= occ_min)
                & (free_clearance_m[r_lo:r_hi, c_lo:c_hi] >= free_min)
           )
            if np.any(sub_safe):
                sr, sc = np.nonzero(sub_safe)
                cand_r = sr + r_lo
                cand_c = sc + c_lo
                dist2_to_cent = (cand_r - mean_r) ** 2 + (cand_c - mean_c) ** 2
                clr_vals = clearance_m[cand_r, cand_c]
                obj = np.sqrt(dist2_to_cent) * resolution - 0.45 * np.minimum(clr_vals, 0.85)
                best_idx = int(np.argmin(obj))
                chosen_rc = (int(cand_r[best_idx]), int(cand_c[best_idx]))
                break

        if chosen_rc is None:
            continue
        gr, gc = chosen_rc
        gx, gy = grid_to_world(gr, gc, origin_x, origin_y, resolution)
        g_clr = float(occ_clearance_m[gr, gc])

        if is_blacklisted(gx, gy, blacklist, blacklist_radius_m, max_goal_failures):
            continue
        if is_blacklisted(cx, cy, blacklist, blacklist_radius_m, max_goal_failures):
            continue

        euclid = math.hypot(gx - rx, gy - ry)
        if euclid < min_goal_dist_m:
            continue

        clusters.append(
            FrontierCluster(
                size_cells=len(comp),
                centroid_xy=(cx, cy),
                goal_xy=(gx, gy),
                goal_clearance_m=g_clr,
                euclid_dist_m=euclid,
           )
       )

    return clusters


def score_frontier(
    cluster: FrontierCluster,
    resolution: float,
    *,
    path_dist_m: float | None = None,
    distance_weight: float = 1.0,
    size_weight: float = 0.35,
) -> float:
    """Lower score is better: distance_weight * path_dist - size_weight * (size_cells * resolution)."""
    dist = cluster.euclid_dist_m if path_dist_m is None else float(path_dist_m)
    size_m = cluster.size_cells * resolution
    return distance_weight * dist - size_weight * size_m


def select_best_frontier(
    clusters: Sequence[FrontierCluster],
    resolution: float,
    path_distances_m: Sequence[float | None] | None = None,
    *,
    distance_weight: float = 1.0,
    size_weight: float = 0.35,
) -> FrontierCluster | None:
    """Return the lowest-scoring frontier cluster, or None if empty."""
    if not clusters:
        return None
    best_cluster: FrontierCluster | None = None
    best_score = float("inf")
    for idx, cl in enumerate(clusters):
        pdist = None if path_distances_m is None else path_distances_m[idx]
        if pdist is not None and not math.isfinite(pdist):
            continue
        sc = score_frontier(
            cl,
            resolution,
            path_dist_m=pdist,
            distance_weight=distance_weight,
            size_weight=size_weight,
       )
        if sc < best_score:
            best_score = sc
            best_cluster = cl
    return best_cluster


def has_unknown_near(
    grid: np.ndarray,
    origin_x: float,
    origin_y: float,
    resolution: float,
    xy: tuple[float, float],
    radius_m: float = 1.0,
) -> bool:
    """Return True if any unknown cell (-1) remains within radius_m of xy."""
    if grid.ndim != 2 or grid.size == 0:
        return False
    h, w = grid.shape
    r, c = world_to_grid(xy[0], xy[1], origin_x, origin_y, resolution)
    rad = max(1, int(math.ceil(radius_m / resolution)))
    r0, r1 = max(0, r - rad), min(h, r + rad + 1)
    c0, c1 = max(0, c - rad), min(w, c + rad + 1)
    if r0 >= r1 or c0 >= c1:
        return False
    return bool(np.any(grid[r0:r1, c0:c1] < 0))
