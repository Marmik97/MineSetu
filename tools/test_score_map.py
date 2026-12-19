"""Unit tests for tools/score_map.py."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from score_map import evaluate_aligned_grids, extract_wall_surface


def _make_corridor_gt(h: int = 40, w: int = 120):
    """Synthetic tunnel GT grid: free interior corridor surrounded by solid rock."""
    gt_free = np.zeros((h, w), dtype=bool)
    gt_free[12:28, 10:110] = True
    gt_occ = ~gt_free
    return gt_occ, gt_free


def test_gt_against_self_scores_one():
    gt_occ, gt_free = _make_corridor_gt()
    gt_wall = extract_wall_surface(gt_occ, gt_free)
    m = evaluate_aligned_grids(gt_wall, gt_free, gt_occ, gt_free, res=0.05, tol_cells=1)
    assert m["occ_iou"] == 1.0
    assert m["occ_precision"] == 1.0
    assert m["occ_recall"] == 1.0
    assert m["free_iou"] == 1.0
    assert m["coverage"] == 1.0


def test_shifted_by_2_cells_scores_lower_than_unshifted():
    gt_occ, gt_free = _make_corridor_gt()
    gt_wall = extract_wall_surface(gt_occ, gt_free)

    unshifted = evaluate_aligned_grids(gt_wall, gt_free, gt_occ, gt_free, res=0.05, tol_cells=1)
    shifted_wall = np.roll(gt_wall, shift=2, axis=0)
    shifted_free = np.roll(gt_free, shift=2, axis=0)
    shifted = evaluate_aligned_grids(shifted_wall, shifted_free, gt_occ, gt_free, res=0.05, tol_cells=1)

    assert shifted["occ_iou"] < unshifted["occ_iou"]
    assert shifted["occ_iou"] < 0.5


def test_shifted_by_1_cell_scores_high():
    gt_occ, gt_free = _make_corridor_gt()
    gt_wall = extract_wall_surface(gt_occ, gt_free)

    shifted_wall = np.roll(gt_wall, shift=1, axis=0)
    shifted_free = np.roll(gt_free, shift=1, axis=0)
    shifted = evaluate_aligned_grids(shifted_wall, shifted_free, gt_occ, gt_free, res=0.05, tol_cells=1)

    assert shifted["occ_iou"] >= 0.95
    assert shifted["free_iou"] >= 0.95


def test_no_occupied_pixels_scores_zero_no_crash():
    gt_occ, gt_free = _make_corridor_gt()
    empty_occ = np.zeros_like(gt_occ)
    m = evaluate_aligned_grids(empty_occ, gt_free, gt_occ, gt_free, res=0.05, tol_cells=1)
    assert m["occ_iou"] == 0.0
    assert m["occ_precision"] == 0.0
    assert m["occ_recall"] == 0.0
