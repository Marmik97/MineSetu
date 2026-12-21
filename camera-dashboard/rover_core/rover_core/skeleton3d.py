"""Centerline ("skeleton") of an occupancy grid's free space, in world metres.

For "reading" a post-blast map quickly -- is this drive still through, where do
the cross-cuts connect -- a thin centerline network says more at a glance than
full wall geometry, and it's far cheaper to send to a browser: a handful of
short line segments instead of one instance per occupied cell. Reuses
`crack_metrics.skeletonize`, which already works on any binary mask, not just
crack masks.
"""
from __future__ import annotations

from typing import List, Tuple

import numpy as np

from .crack_metrics import skeletonize
from .frontiers import GridInfo, OCC_THRESH

Segment = Tuple[Tuple[float, float], Tuple[float, float]]

# 4 of the 8 neighbour offsets -- enough to cover every adjacent pair exactly
# once (the other 4 are the same pairs seen from the other pixel).
_NEIGHBOURS = ((0, 1), (1, 0), (1, 1), (1, -1))


def occupancy_skeleton_segments(grid: np.ndarray, info: GridInfo) -> List[Segment]:
    """One short (x, y) world-metre segment per pair of adjacent skeleton
    pixels. min_region filtering isn't needed here -- unlike crack detection,
    a few stray pixels in open space just add a few harmless dots, not a
    false "crack"."""
    free = (grid >= 0) & (grid < OCC_THRESH)
    if not free.any():
        return []
    skel = skeletonize(free)
    ys, xs = np.nonzero(skel)
    pts = set(zip(ys.tolist(), xs.tolist()))
    segments: List[Segment] = []
    for y, x in pts:
        for dy, dx in _NEIGHBOURS:
            if (y + dy, x + dx) in pts:
                segments.append((info.cell_to_world(y, x), info.cell_to_world(y + dy, x + dx)))
    return segments
