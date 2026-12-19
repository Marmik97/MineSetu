"""Unit tests for rover_nav.scan_mask_node."""

import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from rover_nav.scan_mask_node import mask_ranges


def _make_360_scan(n: int = 720, value: float = 2.5):
    angle_min = -math.pi
    angle_max = math.pi
    angle_inc = (angle_max - angle_min) / n
    return [value] * n, angle_min, angle_inc


def test_front180_masks_rear_passes_front_preserves_length():
    ranges, angle_min, angle_inc = _make_360_scan(720, value=3.0)
    masked = mask_ranges(ranges, angle_min, angle_inc, fov_mode="front180")

    assert len(masked) == len(ranges)

    # Index for 0 deg (forward)
    idx_0 = round((0.0 - angle_min) / angle_inc)
    # Index for -180 deg / +180 deg (directly behind)
    idx_180 = 0

    assert masked[idx_0] == 3.0
    assert math.isnan(masked[idx_180])

    # +89 deg passes, +91 deg is masked
    idx_89 = round((math.radians(89.0) - angle_min) / angle_inc)
    idx_91 = round((math.radians(91.0) - angle_min) / angle_inc)
    assert masked[idx_89] == 3.0
    assert math.isnan(masked[idx_91])


def test_360_mode_is_passthrough():
    ranges, angle_min, angle_inc = _make_360_scan(360, value=1.75)
    out = mask_ranges(ranges, angle_min, angle_inc, fov_mode="360")
    assert out == ranges
    assert len(out) == len(ranges)


def test_custom_sectors_masks_configured_sector():
    ranges, angle_min, angle_inc = _make_360_scan(360, value=4.2)
    out = mask_ranges(
        ranges,
        angle_min,
        angle_inc,
        fov_mode="custom_sectors",
        masked_sectors_deg=[[135.0, 225.0]],
   )
    assert len(out) == len(ranges)
    idx_0 = round((0.0 - angle_min) / angle_inc)
    idx_180 = 0
    assert out[idx_0] == 4.2
    assert math.isnan(out[idx_180])
