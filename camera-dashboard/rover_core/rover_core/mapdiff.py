"""Compare the post-blast SLAM map with the pre-blast planned mine map.

This is the analysis promised in the proposal: find collapsed / blocked
sections, overbreak (rock missing where the plan has rock) and parts of
the plan the robot never reached.

Planned map input
-----------------
A plain image of the mine plan (PNG/JPG/PGM), drawn or exported from the
mine's CAD/survey plan:
    white  (>200)  = planned open roadway / drive
    black  (<60)   = rock / pillar / wall
    anything else  = ignore (labels, legend, grey hatching)
plus a YAML/dict with:
    resolution     metres per pixel of the plan image
    start_px       [col, row] where the robot was placed in the plan image
    start_yaw_deg  robot heading at start, degrees, CCW from image +x (right)

The SLAM map frame (slam_toolbox) starts at the robot's initial pose, so the
robot's placement in the plan is enough to align the two maps. An optional
ECC refinement then corrects small placement errors.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from .frontiers import GridInfo, OCC_THRESH, UNKNOWN


@dataclass
class PlanSpec:
    resolution: float
    start_px: Tuple[float, float]
    start_yaw_deg: float = 0.0


@dataclass
class Region:
    kind: str                 # blocked | overbreak
    area_m2: float
    centroid_px: Tuple[float, float]
    centroid_m: Tuple[float, float]     # metres from robot start, plan axes (x right, y up)
    bbox_px: Tuple[int, int, int, int]  # x, y, w, h


@dataclass
class DiffReport:
    planned_open_m2: float
    as_planned_m2: float
    blocked_m2: float
    not_reached_m2: float
    overbreak_m2: float
    coverage_pct: float
    blocked_pct: float
    regions: List[Region] = field(default_factory=list)
    ecc_correction: Optional[Dict[str, float]] = None

    def as_dict(self):
        d = asdict(self)
        return d


def load_plan(image: np.ndarray):
    g = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    free = g > 200
    rock = g < 60
    return free, rock


def plan_to_slam_affine(spec: PlanSpec, info: GridInfo) -> np.ndarray:
    """2x3 matrix mapping plan pixel (u, v) -> SLAM grid (col, row)."""
    rp, rs = spec.resolution, info.resolution
    su, sv = spec.start_px
    th = math.radians(spec.start_yaw_deg)
    c, s = math.cos(th), math.sin(th)
    # plan pixel -> metres from start (x right, y up), then rotate by -yaw
    ax = np.array([c * rp, -s * rp, -c * rp * su + s * rp * sv])
    ay = np.array([-s * rp, -c * rp, s * rp * su + c * rp * sv])
    M = np.vstack([(ax - [0, 0, info.origin_x]) / rs,
                   (ay - [0, 0, info.origin_y]) / rs])
    return M.astype(np.float64)


def slam_in_plan_frame(grid: np.ndarray, info: GridInfo, spec: PlanSpec,
                       plan_shape: Tuple[int, int]) -> np.ndarray:
    """Resample the SLAM grid into plan pixels. Returns int16 grid (-1 unknown)."""
    M = plan_to_slam_affine(spec, info)
    h, w = plan_shape
    src = grid.astype(np.float32)
    out = cv2.warpAffine(src, M, (w, h), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=float(UNKNOWN))
    return out.astype(np.int16)


def refine_alignment(plan_free: np.ndarray, slam_plan: np.ndarray,
                     max_shift_px: float = 40, max_rot_deg: float = 10):
    """ECC (Euclidean) refinement of the SLAM-in-plan image onto the plan.
    Returns (warp 2x3 or None, info dict)."""
    a = cv2.GaussianBlur(plan_free.astype(np.float32), (0, 0), 3)
    b = cv2.GaussianBlur(((slam_plan >= 0) & (slam_plan < OCC_THRESH)).astype(np.float32), (0, 0), 3)
    if b.sum() < 50:
        return None, {"status": "skipped: too little SLAM data"}
    warp = np.eye(2, 3, dtype=np.float32)
    try:
        _, warp = cv2.findTransformECC(a, b, warp, cv2.MOTION_EUCLIDEAN,
                                       (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 200, 1e-5),
                                       None, 5)
    except cv2.error:
        return None, {"status": "skipped: ECC did not converge"}
    rot = math.degrees(math.atan2(warp[1, 0], warp[0, 0]))
    shift = float(np.hypot(warp[0, 2], warp[1, 2]))
    info = {"status": "applied", "rot_deg": rot, "shift_px": shift}
    if abs(rot) > max_rot_deg or shift > max_shift_px:
        info["status"] = "rejected: correction too large, check start pose"
        return None, info
    return warp, info


def compare(plan_img: np.ndarray, spec: PlanSpec, grid: np.ndarray, info: GridInfo,
            tolerance_m: float = 0.3, min_region_m2: float = 0.25, refine: bool = True):
    """Returns (DiffReport, overlay BGR image, label image)."""
    plan_free, plan_rock = load_plan(plan_img)
    slam = slam_in_plan_frame(grid, info, spec, plan_free.shape)

    ecc_info = None
    if refine:
        warp, ecc_info = refine_alignment(plan_free, slam)
        if warp is not None:
            slam = cv2.warpAffine(slam.astype(np.float32), warp, (slam.shape[1], slam.shape[0]),
                                  flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP,
                                  borderMode=cv2.BORDER_CONSTANT,
                                  borderValue=float(UNKNOWN)).astype(np.int16)

    s_free = (slam >= 0) & (slam < OCC_THRESH)
    s_occ = slam >= OCC_THRESH
    s_unk = slam == UNKNOWN

    # Tolerance band: shrink planned areas so thin SLAM walls sitting slightly
    # off the planned wall line are not reported as changes.
    tol = max(1, int(round(tolerance_m / spec.resolution)))
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * tol + 1, 2 * tol + 1))
    core_free = cv2.erode(plan_free.astype(np.uint8), k) > 0
    core_rock = cv2.erode(plan_rock.astype(np.uint8), k) > 0

    # "Blocked": planned open, but SLAM sees obstacles. SLAM marks only the
    # surface of debris, so fill the space behind it that stayed unknown too
    # when it is enclosed by debris (closing).
    # The debris face is only a thin line in a 2D SLAM map, so grow it into a
    # band of `tolerance_m` so it forms a measurable region.
    blocked = core_free & s_occ
    blocked = cv2.dilate(cv2.morphologyEx(blocked.astype(np.uint8), cv2.MORPH_CLOSE, k), k) > 0
    blocked &= core_free & ~s_free
    as_planned = plan_free & s_free
    not_reached = core_free & s_unk & ~blocked
    overbreak = core_rock & s_free

    px_area = spec.resolution ** 2
    min_px = max(1, int(min_region_m2 / px_area))
    regions: List[Region] = []
    labels = np.zeros(plan_free.shape, np.uint8)   # 0 bg,1 ok,2 blocked,3 unreached,4 overbreak
    labels[as_planned] = 1
    labels[not_reached] = 3
    for kind, mask, code in (("blocked", blocked, 2), ("overbreak", overbreak, 4)):
        n, lab, stats, cents = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
        for i in range(1, n):
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area < min_px:
                continue
            labels[lab == i] = code
            cu, cv_ = cents[i]
            su, sv = spec.start_px
            regions.append(Region(
                kind, area * px_area, (float(cu), float(cv_)),
                ((cu - su) * spec.resolution, -(cv_ - sv) * spec.resolution),
                tuple(int(x) for x in stats[i, :4])))

    regions.sort(key=lambda r: -r.area_m2)      # same numbering in overlay and report
    planned_open = plan_free.sum() * px_area
    blocked_m2 = float((labels == 2).sum() * px_area)
    rep = DiffReport(
        planned_open_m2=float(planned_open),
        as_planned_m2=float(as_planned.sum() * px_area),
        blocked_m2=blocked_m2,
        not_reached_m2=float(not_reached.sum() * px_area),
        overbreak_m2=float((labels == 4).sum() * px_area),
        coverage_pct=float(100 * (as_planned.sum() * px_area) / planned_open) if planned_open else 0.0,
        blocked_pct=float(100 * blocked_m2 / planned_open) if planned_open else 0.0,
        regions=regions,
        ecc_correction=ecc_info,
    )
    return rep, render_overlay(plan_img, labels, slam, regions), labels


COLORS = {1: (90, 200, 90), 2: (40, 40, 230), 3: (160, 160, 160), 4: (230, 150, 30)}


def render_overlay(plan_img, labels, slam, regions):
    base = plan_img if plan_img.ndim == 3 else cv2.cvtColor(plan_img, cv2.COLOR_GRAY2BGR)
    out = (base.astype(np.float32) * 0.55).astype(np.uint8)
    for code, col in COLORS.items():
        out[labels == code] = (0.4 * out[labels == code] + 0.6 * np.array(col)).astype(np.uint8)
    out[slam >= OCC_THRESH] = (20, 20, 20)
    for i, r in enumerate(regions, 1):
        x, y, w, h = r.bbox_px
        col = COLORS[2] if r.kind == "blocked" else COLORS[4]
        cv2.rectangle(out, (x, y), (x + w, y + h), col, 2)
        cv2.putText(out, f"{i}", (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    return out
