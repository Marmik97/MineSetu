"""Measure cracks from a binary segmentation mask.

length  : skeleton length (diagonal steps count as sqrt(2))
width   : 2 x distance-to-edge sampled along the skeleton (mean and max)
scale   : mm per pixel, estimated from the distance to the wall and the
          camera's horizontal field of view (pinhole model, wall roughly
          facing the camera). Without a range the metrics stay in pixels.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Optional

import cv2
import numpy as np

try:
    from skimage.morphology import skeletonize as _sk_skeletonize
except Exception:  # pragma: no cover - fallback when scikit-image missing
    _sk_skeletonize = None

# Width thresholds in mm (configurable). Rough guide for rock/shotcrete faces;
# tune with your mentor / mine safety officer.
SEVERITY_MM = {"minor": 1.0, "moderate": 5.0}   # < minor, < moderate, else severe
SEVERITY_PX = {"minor": 3.0, "moderate": 10.0}


def skeletonize(mask: np.ndarray) -> np.ndarray:
    m = (mask > 0)
    if _sk_skeletonize is not None:
        return _sk_skeletonize(m)
    # Morphological skeleton fallback (less clean, fine for estimates)
    img = m.astype(np.uint8) * 255
    skel = np.zeros_like(img)
    k = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    while cv2.countNonZero(img):
        er = cv2.erode(img, k)
        skel |= cv2.subtract(img, cv2.dilate(er, k))
        img = er
    return skel > 0


def skeleton_length_px(skel: np.ndarray) -> float:
    s = skel.astype(bool)
    # 4-connected links count 1; diagonal links count sqrt(2), but only when the
    # two pixels are not already joined through a shared 4-neighbour.
    straight = (s[:, :-1] & s[:, 1:]).sum() + (s[:-1, :] & s[1:, :]).sum()
    tl, tr, bl, br = s[:-1, :-1], s[:-1, 1:], s[1:, :-1], s[1:, 1:]
    diag = (tl & br & ~tr & ~bl).sum() + (tr & bl & ~tl & ~br).sum()
    length = float(straight) + float(diag) * math.sqrt(2)
    return max(length, float(s.any()))


def mm_per_px(range_m: float, hfov_deg: float, image_width_px: int) -> float:
    """Size of one pixel on a wall `range_m` away, in millimetres."""
    view_width_m = 2 * range_m * math.tan(math.radians(hfov_deg) / 2)
    return view_width_m / image_width_px * 1000.0


@dataclass
class CrackMetrics:
    area_px: int
    length_px: float
    mean_width_px: float
    max_width_px: float
    mm_per_px: Optional[float] = None
    length_mm: Optional[float] = None
    mean_width_mm: Optional[float] = None
    max_width_mm: Optional[float] = None
    severity: str = "unknown"

    def as_dict(self):
        return asdict(self)


def severity_for(max_width: float, in_mm: bool) -> str:
    t = SEVERITY_MM if in_mm else SEVERITY_PX
    if max_width < t["minor"]:
        return "minor"
    if max_width < t["moderate"]:
        return "moderate"
    return "severe"


def measure(mask: np.ndarray, scale_mm_per_px: Optional[float] = None) -> CrackMetrics:
    m = (mask > 0).astype(np.uint8)
    area = int(m.sum())
    if area == 0:
        return CrackMetrics(0, 0.0, 0.0, 0.0, scale_mm_per_px)
    skel = skeletonize(m)
    length = skeleton_length_px(skel)
    # distance from each crack pixel to the nearest background pixel
    dist = cv2.distanceTransform(np.pad(m, 1), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1]
    w = dist[skel] * 2.0 - 1.0  # centre-pixel correction: 1-px line -> width 1
    w = np.clip(w, 1.0, None)
    # 95th percentile instead of max: skeleton spurs at blob ends inflate the max
    mean_w, max_w = float(w.mean()), float(np.percentile(w, 95))
    cm = CrackMetrics(area, length, mean_w, max_w)
    if scale_mm_per_px:
        cm.mm_per_px = scale_mm_per_px
        cm.length_mm = length * scale_mm_per_px
        cm.mean_width_mm = mean_w * scale_mm_per_px
        cm.max_width_mm = max_w * scale_mm_per_px
        cm.severity = severity_for(cm.max_width_mm, True)
    else:
        cm.severity = severity_for(max_w, False)
    return cm


def pixel_bearing(cx_px: float, image_width_px: int, hfov_deg: float) -> float:
    """Bearing (rad, +left / CCW) of an image column from the optical axis."""
    f = (image_width_px / 2) / math.tan(math.radians(hfov_deg) / 2)
    return -math.atan2(cx_px - image_width_px / 2, f)
