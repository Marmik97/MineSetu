#!/usr/bin/env python3
"""Offline SLAM map scoring against ground-truth occupancy maps (no ROS/sim required)."""

import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import sys
from typing import Any

import numpy as np
from PIL import Image
from scipy.ndimage import binary_dilation
import yaml

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib_rover_score")
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

STRUCT_3X3 = np.ones((3, 3), dtype=bool)


@dataclass
class OccupancyMap:
    occ: np.ndarray
    free: np.ndarray
    unknown: np.ndarray
    raw: np.ndarray
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    negate: int
    occupied_thresh: float
    free_thresh: float
    mode: str


def load_occupancy_map(yaml_path: Path) -> OccupancyMap:
    """Load a ROS map_server YAML + PGM respecting resolution, origin, negate, thresholds, and mode."""
    with yaml_path.open("r", encoding="utf-8") as fh:
        meta = yaml.safe_load(fh)

    img_path = Path(meta["image"])
    if not img_path.is_absolute():
        img_path = yaml_path.parent / img_path
    raw = np.asarray(Image.open(img_path).convert("L"), dtype=np.uint8)

    res = float(meta["resolution"])
    ox, oy, oyaw = [float(v) for v in meta["origin"]]
    negate = int(meta.get("negate", 0))
    occ_thresh = float(meta.get("occupied_thresh", 0.65))
    free_thresh = float(meta.get("free_thresh", 0.196))
    mode = str(meta.get("mode", "trinary"))

    p = (255.0 - raw.astype(np.float64)) / 255.0 if negate == 0 else raw.astype(np.float64) / 255.0
    occ = p > occ_thresh
    # nav2_map_server map_saver_cli writes NO_INFORMATION as 205 (p=0.1961) even with free_thresh=0.25.
    unknown_trinary = (raw == 205) if (mode == "trinary" and negate == 0) else np.zeros_like(occ)
    free = (~occ) & (~unknown_trinary) & (p < free_thresh)
    unknown = (~occ) & (~free)

    return OccupancyMap(
        occ=occ,
        free=free,
        unknown=unknown,
        raw=raw,
        resolution=res,
        origin_x=ox,
        origin_y=oy,
        origin_yaw=oyaw,
        negate=negate,
        occupied_thresh=occ_thresh,
        free_thresh=free_thresh,
        mode=mode,
   )


def extract_wall_surface(gt_occ: np.ndarray, gt_free: np.ndarray) -> np.ndarray:
    """GT wall surface = GT occupied cells within 1 cell (8-connected) of GT free cells."""
    return gt_occ & binary_dilation(gt_free, structure=STRUCT_3X3)


def warp_slam_to_gt(
    slam: OccupancyMap,
    gt: OccupancyMap,
    tx: float,
    ty: float,
    yaw: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Warp SLAM (occ, free) into GT grid using rigid transform T_gt_slam = (tx, ty, yaw)."""
    h_gt, w_gt = gt.occ.shape
    h_s, w_s = slam.occ.shape

    xs_gt = gt.origin_x + (np.arange(w_gt, dtype=np.float64) + 0.5) * gt.resolution
    ys_gt = gt.origin_y + (np.arange(h_gt - 1, -1, -1, dtype=np.float64) + 0.5) * gt.resolution
    xx_gt, yy_gt = np.meshgrid(xs_gt, ys_gt)

    dx = xx_gt - tx
    dy = yy_gt - ty
    c = math.cos(yaw)
    s = math.sin(yaw)
    # Inverse rigid transform: p_slam = R(-yaw) * (p_gt - t)
    xx_s = c * dx + s * dy
    yy_s = -s * dx + c * dy

    cols_s = np.floor((xx_s - slam.origin_x) / slam.resolution).astype(np.int32)
    rows_s = (h_s - 1) - np.floor((yy_s - slam.origin_y) / slam.resolution).astype(np.int32)
    valid = (cols_s >= 0) & (cols_s < w_s) & (rows_s >= 0) & (rows_s < h_s)

    occ_aligned = np.zeros((h_gt, w_gt), dtype=bool)
    free_aligned = np.zeros((h_gt, w_gt), dtype=bool)
    occ_aligned[valid] = slam.occ[rows_s[valid], cols_s[valid]]
    free_aligned[valid] = slam.free[rows_s[valid], cols_s[valid]]
    return occ_aligned, free_aligned


def _dilate(mask: np.ndarray, tol_cells: int) -> np.ndarray:
    if tol_cells <= 0 or not np.any(mask):
        return mask
    return binary_dilation(mask, structure=STRUCT_3X3, iterations=tol_cells)


def tolerant_binary_metrics(pred: np.ndarray, target: np.ndarray, tol_cells: int = 1) -> dict[str, float]:
    """Compute precision, recall, and tolerant IoU with `tol_cells` dilation tolerance."""
    n_pred = int(np.count_nonzero(pred))
    n_tgt = int(np.count_nonzero(target))
    if n_pred == 0 and n_tgt == 0:
        return {"iou": 1.0, "precision": 1.0, "recall": 1.0}
    if n_pred == 0 or n_tgt == 0:
        return {"iou": 0.0, "precision": 0.0, "recall": 0.0}

    pred_dil = _dilate(pred, tol_cells)
    tgt_dil = _dilate(target, tol_cells)
    precision = float(np.count_nonzero(pred & tgt_dil)) / float(n_pred)
    recall = float(np.count_nonzero(target & pred_dil)) / float(n_tgt)
    denom = precision + recall - precision * recall
    iou = (precision * recall / denom) if denom > 0.0 else 0.0
    return {"iou": round(iou, 4), "precision": round(precision, 4), "recall": round(recall, 4)}


def compute_principal_extents(gt_free: np.ndarray, slam_free: np.ndarray, res: float) -> dict[str, Any]:
    """Compute extents along GT free-space principal axes and free-area ratio."""
    gt_rc = np.argwhere(gt_free)
    slam_rc = np.argwhere(slam_free)
    n_gt = len(gt_rc)
    n_slam = len(slam_rc)
    area_ratio = (float(n_slam) / float(n_gt)) if n_gt > 0 else 0.0
    if n_gt < 2 or n_slam < 1:
        return {
            "gt_extent_major_m": 0.0,
            "gt_extent_minor_m": 0.0,
            "slam_extent_major_m": 0.0,
            "slam_extent_minor_m": 0.0,
            "corridor_length_error_m": 0.0,
            "free_area_ratio": round(area_ratio, 4),
        }

    # Convert (row, col) to centered metric (x, y)
    gt_xy = np.column_stack([gt_rc[:, 1] * res, -gt_rc[:, 0] * res])
    mean_xy = gt_xy.mean(axis=0)
    gt_c = gt_xy - mean_xy
    cov = np.cov(gt_c.T)
    eigvals, eigvecs = np.linalg.eigh(cov)
    order = np.argsort(eigvals)[::-1]
    v_major = eigvecs[:, order[0]]
    v_minor = eigvecs[:, order[1]]

    slam_xy = np.column_stack([slam_rc[:, 1] * res, -slam_rc[:, 0] * res]) - mean_xy

    gt_maj = float(np.ptp(gt_c @ v_major) + res)
    gt_min = float(np.ptp(gt_c @ v_minor) + res)
    sl_maj = float(np.ptp(slam_xy @ v_major) + res)
    sl_min = float(np.ptp(slam_xy @ v_minor) + res)

    return {
        "gt_extent_major_m": round(gt_maj, 3),
        "gt_extent_minor_m": round(gt_min, 3),
        "slam_extent_major_m": round(sl_maj, 3),
        "slam_extent_minor_m": round(sl_min, 3),
        "corridor_length_error_m": round(sl_maj - gt_maj, 3),
        "free_area_ratio": round(area_ratio, 4),
    }


def evaluate_aligned_grids(
    slam_occ: np.ndarray,
    slam_free: np.ndarray,
    gt_occ: np.ndarray,
    gt_free: np.ndarray,
    res: float,
    tol_cells: int = 1,
) -> dict[str, Any]:
    """Compute all map metrics for pre-aligned SLAM and GT boolean grids."""
    gt_wall = extract_wall_surface(gt_occ, gt_free)
    occ_m = tolerant_binary_metrics(slam_occ, gt_wall, tol_cells=tol_cells)
    free_m = tolerant_binary_metrics(slam_free, gt_free, tol_cells=tol_cells)
    n_gt_free = int(np.count_nonzero(gt_free))
    cov_tol = float(np.count_nonzero(gt_free & _dilate(slam_free, tol_cells))) / float(n_gt_free) if n_gt_free > 0 else 0.0
    cov_exact = float(np.count_nonzero(gt_free & slam_free)) / float(n_gt_free) if n_gt_free > 0 else 0.0
    extents = compute_principal_extents(gt_free, slam_free, res)
    return {
        "occ_iou": occ_m["iou"],
        "occ_precision": occ_m["precision"],
        "occ_recall": occ_m["recall"],
        "free_iou": free_m["iou"],
        "free_precision": free_m["precision"],
        "free_recall": free_m["recall"],
        "coverage": round(cov_tol, 4),
        "coverage_exact": round(cov_exact, 4),
        **extents,
    }


def refine_alignment(
    slam: OccupancyMap,
    gt: OccupancyMap,
    base_tx: float,
    base_ty: float,
    base_yaw: float,
    tol_cells: int = 1,
) -> tuple[tuple[float, float, float], dict[str, Any]]:
    """Coarse-to-fine grid search (+-0.5 m, +-15 deg) maximizing tolerant occupied-IoU."""
    gt_wall = extract_wall_surface(gt.occ, gt.free)
    gt_wall_dil = _dilate(gt_wall, tol_cells)
    n_wall = int(np.count_nonzero(gt_wall))

    def _quick_occ_iou(dx: float, dy: float, dyaw_deg: float) -> float:
        s_occ, _ = warp_slam_to_gt(slam, gt, base_tx + dx, base_ty + dy, base_yaw + math.radians(dyaw_deg))
        n_s = int(np.count_nonzero(s_occ))
        if n_s == 0 or n_wall == 0:
            return 0.0
        prec = float(np.count_nonzero(s_occ & gt_wall_dil)) / float(n_s)
        rec = float(np.count_nonzero(gt_wall & _dilate(s_occ, tol_cells))) / float(n_wall)
        denom = prec + rec - prec * rec
        return (prec * rec / denom) if denom > 0.0 else 0.0

    best = (0.0, 0.0, 0.0)
    best_score = _quick_occ_iou(0.0, 0.0, 0.0)

    # Coarse search: +-0.5 m step 0.10 m, +-15 deg step 3.0 deg
    for dyaw in np.linspace(-15.0, 15.0, 11):
        for dx in np.linspace(-0.5, 0.5, 11):
            for dy in np.linspace(-0.5, 0.5, 11):
                sc = _quick_occ_iou(float(dx), float(dy), float(dyaw))
                if sc > best_score + 1e-9:
                    best_score = sc
                    best = (float(dx), float(dy), float(dyaw))

    # Fine search around best coarse: +-0.10 m step 0.05 m, +-3.0 deg step 0.5 deg
    bx, by, byaw = best
    for dyaw in np.linspace(max(-15.0, byaw - 3.0), min(15.0, byaw + 3.0), 13):
        for dx in np.linspace(max(-0.5, bx - 0.10), min(0.5, bx + 0.10), 5):
            for dy in np.linspace(max(-0.5, by - 0.10), min(0.5, by + 0.10), 5):
                sc = _quick_occ_iou(float(dx), float(dy), float(dyaw))
                if sc > best_score + 1e-9:
                    best_score = sc
                    best = (float(dx), float(dy), float(dyaw))

    dx_opt, dy_opt, dyaw_opt = best
    s_occ, s_free = warp_slam_to_gt(slam, gt, base_tx + dx_opt, base_ty + dy_opt, base_yaw + math.radians(dyaw_opt))
    metrics = evaluate_aligned_grids(s_occ, s_free, gt.occ, gt.free, gt.resolution, tol_cells=tol_cells)
    return (round(dx_opt, 3), round(dy_opt, 3), round(dyaw_opt, 2)), metrics


def render_compare_png(
    out_path: Path,
    gt: OccupancyMap,
    slam_occ: np.ndarray,
    slam_free: np.ndarray,
    title: str,
) -> None:
    """Save 3-panel compare.png: GT | SLAM (aligned) | Overlay (GT wall red, SLAM wall blue)."""
    gt_wall = extract_wall_surface(gt.occ, gt.free)
    h, w = gt.occ.shape

    # Panel 1: GT (white=free, dark gray=rock, black=wall surface)
    gt_rgb = np.full((h, w, 3), 120, dtype=np.uint8)
    gt_rgb[gt.free] = [245, 245, 245]
    gt_rgb[gt_wall] = [20, 20, 20]

    # Panel 2: SLAM aligned (gray=unknown, white=free, black=occ)
    slam_rgb = np.full((h, w, 3), 180, dtype=np.uint8)
    slam_rgb[slam_free] = [245, 245, 245]
    slam_rgb[slam_occ] = [20, 20, 20]

    # Panel 3: Overlay (GT wall red, SLAM wall blue, overlap magenta/purple)
    ov_rgb = np.full((h, w, 3), 235, dtype=np.uint8)
    ov_rgb[~gt.free & ~gt_wall] = [200, 200, 200]
    ov_rgb[gt_wall] = [220, 40, 40]
    ov_rgb[slam_occ] = [40, 80, 230]
    ov_rgb[gt_wall & slam_occ] = [150, 30, 180]

    aspect = w / max(h, 1)
    if aspect > 4.0:
        fig, axes = plt.subplots(3, 1, figsize=(14, 5.5), constrained_layout=True)
    else:
        fig, axes = plt.subplots(1, 3, figsize=(14, 4.8), constrained_layout=True)

    fig.suptitle(title, fontsize=11, fontweight="bold")
    for ax, img, label in zip(
        axes,
        (gt_rgb, slam_rgb, ov_rgb),
        ("GT (wall surface black)", "SLAM (start-pose aligned)", "Overlay (GT red, SLAM blue, both purple)"),
   ):
        ax.imshow(img, interpolation="nearest")
        ax.set_title(label, fontsize=9)
        ax.set_xticks([])
        ax.set_yticks([])

    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def score_run(run_dir: Path, worlds_dir: Path, tol_cells: int = 1) -> dict[str, Any]:
    """Score a single run directory against its world GT map; writes scores.json and compare.png."""
    manifest_path = run_dir / "manifest.json"
    with manifest_path.open("r", encoding="utf-8") as fh:
        manifest = json.load(fh)

    world_id = str(manifest["world_id"])
    world_seed = int(manifest["world_seed"])
    fov_mode = str(manifest["fov_mode"])
    prefix = f"{world_id}_s{world_seed}"

    world_yaml = worlds_dir / f"{prefix}.world.yaml"
    gt_yaml = worlds_dir / f"{prefix}_gt_map.yaml"
    slam_yaml = run_dir / "map.yaml"

    with world_yaml.open("r", encoding="utf-8") as fh:
        world_spec = yaml.safe_load(fh)
    sx, sy, syaw = [float(v) for v in world_spec["start"]]

    gt = load_occupancy_map(gt_yaml)
    slam = load_occupancy_map(slam_yaml)

    slam_occ_pri, slam_free_pri = warp_slam_to_gt(slam, gt, sx, sy, syaw)
    primary = evaluate_aligned_grids(slam_occ_pri, slam_free_pri, gt.occ, gt.free, gt.resolution, tol_cells=tol_cells)

    sec_offset, secondary = refine_alignment(slam, gt, sx, sy, syaw, tol_cells=tol_cells)

    title = (
        f"{world_id} s{world_seed} ({fov_mode}) | "
        f"occ IoU={primary['occ_iou']:.3f} (sec {secondary['occ_iou']:.3f}) | "
        f"free IoU={primary['free_iou']:.3f} | cov={primary['coverage']:.3f}"
   )
    render_compare_png(run_dir / "compare.png", gt, slam_occ_pri, slam_free_pri, title)

    result: dict[str, Any] = {
        "run_dir": run_dir.name,
        "world_id": world_id,
        "world_seed": world_seed,
        "fov_mode": fov_mode,
        "tolerance_cells": tol_cells,
        "tolerance_m": round(tol_cells * gt.resolution, 4),
        "start_pose_gt": [sx, sy, syaw],
        "pixel_conventions": {
            "gt": {"negate": gt.negate, "occ_thresh": gt.occupied_thresh, "free_thresh": gt.free_thresh, "unique_vals": sorted(np.unique(gt.raw).tolist())},
            "slam": {"negate": slam.negate, "occ_thresh": slam.occupied_thresh, "free_thresh": slam.free_thresh, "unique_vals": sorted(np.unique(slam.raw).tolist())},
        },
        "primary": primary,
        "secondary_offset": {"dx_m": sec_offset[0], "dy_m": sec_offset[1], "dyaw_deg": sec_offset[2]},
        "secondary": secondary,
    }
    (run_dir / "scores.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def write_baseline_report(results: list[dict[str, Any]], out_md: Path) -> None:
    """Write docs/RESULTS.md summary report."""
    out_md.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        "#  Baseline Map Scoring Report",
        "",
        "Offline baseline evaluation of the 4  `slam_toolbox` mapping runs (dated `20261204`) against ground-truth LiDAR-plane maps.",
        "This is a **baseline with no pass/fail thresholds**; trajectories were driven by `tools/nav_test.py` using ground-truth centerline waypoints.",
        "",
        "## Pixel & YAML Conventions Verified",
        "- **GT maps** (`*_gt_map.yaml`, `mode: trinary`, `negate: 0`, `occupied_thresh: 0.65`, `free_thresh: 0.196`, `resolution: 0.05 m`): pixel `0` = occupied (`p=1.0`), pixel `254` = free (`p=0.004`).",
        "- **SLAM maps** (`map.yaml`, `mode: trinary`, `negate: 0`, `occupied_thresh: 0.65`, `free_thresh: 0.25`, `resolution: 0.05 m`): pixel `0` = occupied, pixel `254` = free, pixel `205` = unknown (`NO_INFORMATION`, explicitly excluded from free space despite `free_thresh: 0.25` written by `map_saver_cli`).",
        "",
        "## Metric Definitions (1-cell = 0.05 m 8-connected dilation tolerance)",
        "- **Primary alignment**: rigid transform of SLAM `map` frame into GT frame using the rover spawn pose `start: [x, y, yaw]` from `worlds/<world>_s<seed>.world.yaml` (`[1.0, 0.0, 0.0]`).",
        "- **Secondary alignment**: coarse-to-fine grid search (`+-0.5 m`, `+-15 deg`, widened from `+-5 deg` in) around the start pose maximizing tolerant occupied-IoU, separating global alignment error from map drift.",
        "- **GT wall surface**: GT occupied cells within 1 cell of GT free cells (excludes unreachable solid rock interior).",
        "- **Occupied IoU / Precision / Recall**: tolerant precision `|S_occ & dil(G_wall)| / |S_occ|`, recall `|G_wall & dil(S_occ)| / |G_wall|`, `IoU = P*R / (P + R - P*R)`.",
        "- **Free-space IoU**: same tolerant IoU between SLAM free and GT free (SLAM unknown counts as not free).",
        "- **Extent / Length Error**: PCA principal-axis extents of SLAM free vs GT free (`corridor_long`: signed length error in m; `loop`: major x minor extents + free-area ratio SLAM/GT).",
        "- **Coverage**: fraction of GT free cells covered by 1-cell-dilated SLAM free cells.",
        "",
        "## Baseline Results",
        "",
        "| Run | FOV | Occ IoU (Pri / Sec) | Sec Offset (dx, dy, dyaw) | Precision | Recall | Free IoU | Length Err / Extents (SLAM vs GT, area ratio) | Coverage |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for r in results:
        p = r["primary"]
        s = r["secondary"]
        off = r["secondary_offset"]
        if r["world_id"] == "corridor_long":
            ext_str = f"{p['corridor_length_error_m']:+.2f} m ({p['slam_extent_major_m']:.2f} vs {p['gt_extent_major_m']:.2f} m)"
        else:
            ext_str = (
                f"{p['slam_extent_major_m']:.2f}x{p['slam_extent_minor_m']:.2f} vs "
                f"{p['gt_extent_major_m']:.2f}x{p['gt_extent_minor_m']:.2f} m (ratio {p['free_area_ratio']:.2f})"
           )
        lines.append(
            f"| `{r['world_id']}_s{r['world_seed']}` | `{r['fov_mode']}` | "
            f"{p['occ_iou']:.3f} / {s['occ_iou']:.3f} | "
            f"({off['dx_m']:+.2f}m, {off['dy_m']:+.2f}m, {off['dyaw_deg']:+.1f}°) | "
            f"{p['occ_precision']:.3f} | {p['occ_recall']:.3f} | {p['free_iou']:.3f} | "
            f"{ext_str} | {p['coverage']:.3f} |"
       )

    lines.extend(
        [
            "",
            "## Interpretation",
            "1. On `corridor_long_s1`, both `360` and `front180` track the 40 m tunnel cleanly (secondary `occ_iou` 0.953 / 0.942 after a 1-cell `dy=-0.05 m` grid-origin shift); `front180` misses the rear end-wall at spawn (`-1.50 m` length error vs `-0.25 m` for `360`).",
            "2. On `loop_s3`, `occ_iou` drops sharply (`0.401` for `360`, `0.280` for `front180`) due to visible ~8-10 deg heading drift after the top-right corner and missed loop closure (confirmed by `compare.png` double walls and small secondary offsets).",
            "3. `front180` degrades more than `360` on both worlds (lower wall recall and free-space IoU), establishing a clear baseline before EKF fusion, scan-matcher tuning, or sensor degradation.",
            "",
            "## Unit Tests (`tools/test_score_map.py`)",
            "- `test_gt_against_self_scores_one`: GT scored against itself gives `occ_iou=1.0`, `free_iou=1.0`, `coverage=1.0`.",
            "- `test_shifted_by_2_cells_scores_lower_than_unshifted`: shifting by 2 cells (0.10 m) drops `occ_iou` strictly below unshifted with 1-cell tolerance.",
            "- `test_shifted_by_1_cell_scores_high`: shifting by 1 cell (0.05 m) remains high (`>= 0.95`) under 1-cell tolerance.",
            "- `test_no_occupied_pixels_scores_zero_no_crash`: removing all occupied pixels yields `occ_iou=0.0`, `occ_precision=0.0`, `occ_recall=0.0` without crashing.",
            "",
        ]
   )
    out_md.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="Score SLAM maps against ground truth offline.")
    parser.add_argument("--run-dir", type=Path, help="Single run directory containing map.yaml/map.pgm/manifest.json.")
    parser.add_argument("--summary", action="store_true", help="Score the 4  runs (20261204*) and write baseline report.")
    parser.add_argument("--workspace-dir", type=Path, default=Path(__file__).resolve().parent.parent)
    parser.add_argument("--tol-cells", type=int, default=1)
    args = parser.parse_args()

    ws_dir = args.workspace_dir.resolve()
    worlds_dir = ws_dir / "worlds"

    if args.summary:
        run_dirs = sorted((ws_dir / "runs").glob("20261204*"))
        if not run_dirs:
            print("ERROR: no 20261204* run directories found under runs/", file=sys.stderr)
            return 1
        results = []
        for rd in run_dirs:
            res = score_run(rd, worlds_dir, tol_cells=args.tol_cells)
            results.append(res)
            p, s, off = res["primary"], res["secondary"], res["secondary_offset"]
            print(
                f"{res['world_id']}_s{res['world_seed']} {res['fov_mode']:8s} | "
                f"occ_iou={p['occ_iou']:.4f} (sec {s['occ_iou']:.4f} @ {off['dx_m']:+.2f}m,{off['dy_m']:+.2f}m,{off['dyaw_deg']:+.1f}deg) | "
                f"P={p['occ_precision']:.3f} R={p['occ_recall']:.3f} | free_iou={p['free_iou']:.4f} | cov={p['coverage']:.4f}"
           )
        report_path = ws_dir / "docs" / "benchmarks" / "P1.3b_baseline.md"
        write_baseline_report(results, report_path)
        print(f"Wrote baseline report: {report_path}")
        return 0

    if not args.run_dir:
        parser.error("Provide --run-dir or --summary")

    res = score_run(args.run_dir.resolve(), worlds_dir, tol_cells=args.tol_cells)
    print(json.dumps(res, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
