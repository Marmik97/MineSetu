#!/usr/bin/env python3
"""Nav2 benchmark & diagnostic harness (TEST tool: may read world YAML and /ground_truth/pose).

Launches full_nav.launch.py (unless --no-launch), sends NavigateToPose goals sequentially
into live SLAM /map, samples nav-stack CPU (psutil), computes true-footprint GT wall clearance
at >=20 Hz & collision/stuck flags, logs 10 Hz corner/BT/costmap diagnostics, saves & scores
the SLAM map via score_map.py, and writes nav_result.json, summary.txt, path_vs_gt.png,
corner_trace.png, recovery costmap crops, replay.npz, and replay.mp4.
"""

import argparse
import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from typing import Any

import numpy as np
from PIL import Image
import psutil
from scipy.ndimage import distance_transform_edt
import yaml

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib_rover_nav")
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parent))
from make_replay import render_replay
from run_manifest import get_git_info, write_manifest
from score_map import OccupancyMap, load_occupancy_map
from simctl import ensure_clean, managed_sim, write_summary

NAV_STACK_PROCS = (
    "component_container",
    "controller_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "lifecycle_manager",
    "async_slam_toolbox",
    "ekf_node",
)

TOUCH_THRESH_M = 0.02  # 2 cm true-footprint touch threshold
GT_GOAL_TOL_M = 0.35   # GT within 0.35 m of goal when Nav2 reports success


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def build_footprint_sample_pts(chassis_l: float, chassis_w: float, wheel_outer_y: float) -> np.ndarray:
    """Return (M, 2) perimeter sample points in base_link for real chassis + wheel collision."""
    hl = chassis_l / 2.0
    hw = chassis_w / 2.0
    pts: list[tuple[float, float]] = []
    # Top/bottom edges along x
    xs = np.linspace(-hl, hl, 15)
    for xv in xs:
        pts.append((float(xv), hw))
        pts.append((float(xv), -hw))
    # Front/rear edges along y
    ys = np.linspace(-hw, hw, 12)
    for yv in ys:
        pts.append((hl, float(yv)))
        pts.append((-hl, float(yv)))
    # Outer lateral extents of sphere wheel collisions (y = +/- (track_sep/2 + wheel_r))
    if wheel_outer_y > hw:
        for xv in (-0.03, 0.0, 0.03):
            pts.append((xv, wheel_outer_y))
            pts.append((xv, -wheel_outer_y))
    return np.array(pts, dtype=np.float64)


def footprint_clearance_single(
    x: float,
    y: float,
    yaw: float,
    fp_pts: np.ndarray,
    gt: OccupancyMap,
    edt_m: np.ndarray,
) -> float:
    """Minimum Euclidean distance (m) from rotated true footprint perimeter to nearest GT wall cell."""
    c, s = math.cos(yaw), math.sin(yaw)
    wx = x + c * fp_pts[:, 0] - s * fp_pts[:, 1]
    wy = y + s * fp_pts[:, 0] + c * fp_pts[:, 1]
    h, w = gt.occ.shape
    cols = np.floor((wx - gt.origin_x) / gt.resolution).astype(np.int32)
    rows = (h - 1) - np.floor((wy - gt.origin_y) / gt.resolution).astype(np.int32)
    valid = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
    if not np.all(valid):
        return 0.0
    return float(np.min(edt_m[rows, cols]))


def build_goals_from_world(
    spec: dict[str, Any],
    spacing_m: float = 5.0,
    end_margin_m: float = 1.5,
    hazard_erosion_m: float = 0.5436,
) -> list[tuple[float, float, float]]:
    """Build world-frame (x, y, yaw) goals from spec['goals'] if present, else along primary corridor."""
    if spec.get("goals"):
        return [(float(g["pos"][0]), float(g["pos"][1]), float(g["pos"][2])) for g in spec["goals"]]
    corridor = spec["corridors"][0]
    pts = [(float(p[0]), float(p[1])) for p in corridor["points"]]
    closed = bool(corridor.get("closed", False))
    width = float(corridor.get("width", 1.8))
    start_x, start_y, start_yaw = [float(v) for v in spec["start"]]

    hazards: list[tuple[float, float, float]] = []
    # Required clearance: circumscribed radius + 0.15 m (from config/rover.yaml nav.goal_audit_erosion_radius_m)
    for pit in spec.get("features", {}).get("pits", []):
        cx, cy = float(pit["center"][0]), float(pit["center"][1])
        r = max(float(pit["size"][0]), float(pit["size"][1])) / 2.0 + hazard_erosion_m
        hazards.append((cx, cy, r))
    for rub in spec.get("features", {}).get("rubble", []):
        cx, cy = float(rub["pos"][0]), float(rub["pos"][1])
        r = max(float(rub["size"][0]), float(rub["size"][1])) / 2.0 + hazard_erosion_m
        hazards.append((cx, cy, r))

    segments: list[tuple[tuple[float, float], tuple[float, float]]] = []
    if closed:
        segments.append(((start_x, start_y), pts[1]))
        for i in range(1, len(pts) - 1):
            segments.append((pts[i], pts[i + 1]))
        segments.append((pts[-1], pts[0]))
        segments.append((pts[0], (start_x, start_y)))
    else:
        segments.append(((start_x, start_y), pts[1]))
        for i in range(1, len(pts) - 1):
            segments.append((pts[i], pts[i + 1]))
        a, b = segments[-1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        seg_len = math.hypot(dx, dy)
        if seg_len > end_margin_m + 0.2:
            scale = (seg_len - end_margin_m) / seg_len
            segments[-1] = (a, (a[0] + dx * scale, a[1] + dy * scale))

    def _clear_of_hazards(px: float, py: float) -> bool:
        return not any(math.hypot(px - hx, py - hy) < hr for hx, hy, hr in hazards)

    def _slide_along_segment(a: tuple[float, float], ux: float, uy: float, d_cur: float, seg_len: float) -> tuple[float, float]:
        px, py = a[0] + ux * d_cur, a[1] + uy * d_cur
        if _clear_of_hazards(px, py):
            return px, py
        # Slide longitudinally along corridor centerline (never laterally into walls)
        for delta in (0.6, -0.6, 1.0, -1.0, 1.4, -1.4, 1.8, -1.8):
            d_try = d_cur + delta
            if 0.4 <= d_try <= seg_len - 0.4:
                tx, ty = a[0] + ux * d_try, a[1] + uy * d_try
                if _clear_of_hazards(tx, ty):
                    return tx, ty
        return px, py

    goals: list[tuple[float, float, float]] = []
    accum = 0.0
    for seg_idx, (a, b) in enumerate(segments):
        dx, dy = b[0] - a[0], b[1] - a[1]
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-3:
            continue
        ux, uy = dx / seg_len, dy / seg_len
        seg_yaw = math.atan2(dy, dx)

        dist = spacing_m - accum
        while dist <= seg_len + 1e-6:
            d_clamped = min(dist, seg_len)
            px, py = _slide_along_segment(a, ux, uy, d_clamped, seg_len)
            goals.append((px, py, seg_yaw))
            dist += spacing_m
        accum = seg_len - (dist - spacing_m)

        if seg_idx == len(segments) - 1:
            fx, fy = _slide_along_segment(a, ux, uy, seg_len, seg_len) if not closed else (b[0], b[1])
            fyaw = start_yaw if closed else seg_yaw
            if not goals or math.hypot(fx - goals[-1][0], fy - goals[-1][1]) > 1.5:
                goals.append((fx, fy, fyaw))
            else:
                goals[-1] = (fx, fy, fyaw)

    return goals


def parse_goals_arg(raw: str) -> list[tuple[float, float, float]]:
    out: list[tuple[float, float, float]] = []
    for item in raw.split(";"):
        item = item.strip()
        if not item:
            continue
        parts = [float(p.strip()) for p in item.split(",")]
        if len(parts) == 2:
            out.append((parts[0], parts[1], 0.0))
        elif len(parts) == 3:
            out.append((parts[0], parts[1], parts[2]))
        else:
            raise ValueError(f"Invalid goal '{item}': expected x,y or x,y,yaw")
    return out


def world_to_map_pose(wx: float, wy: float, wyaw: float, start: tuple[float, float, float]) -> tuple[float, float, float]:
    sx, sy, syaw = start
    dx, dy = wx - sx, wy - sy
    c, s = math.cos(syaw), math.sin(syaw)
    return (c * dx + s * dy, -s * dx + c * dy, wrap_angle(wyaw - syaw))


def map_to_world_xy(mx: float, my: float, start: tuple[float, float, float]) -> tuple[float, float]:
    sx, sy, syaw = start
    c, s = math.cos(syaw), math.sin(syaw)
    return (sx + c * mx - s * my, sy + s * mx + c * my)


def sample_costmap_cell(cm: dict[str, Any] | None, mx: float, my: float) -> dict[str, Any]:
    if cm is None:
        return {"status": "no_costmap", "val": None}
    res = cm["res"]
    ox, oy = cm["ox"], cm["oy"]
    w, h = cm["w"], cm["h"]
    col = int(math.floor((mx - ox) / res))
    row = int(math.floor((my - oy) / res))
    if not (0 <= row < h and 0 <= col < w):
        return {"status": "out_of_bounds", "val": None, "rc": [row, col]}
    val = int(cm["grid"][row, col])
    if val < 0:
        label = "unknown"
    elif val == 0:
        label = "free"
    elif val >= 100:
        label = "lethal"
    elif val >= 99:
        label = "inscribed"
    else:
        label = f"inflated({val})"
    return {"status": label, "val": val, "rc": [row, col]}


def save_costmap_crop(
    cm: dict[str, Any] | None,
    rover_map: tuple[float, float, float],
    plan_map: list[tuple[float, float]],
    goal_map: tuple[float, float, float],
    half_l: float,
    half_w: float,
    title: str,
    out_png: Path,
    window_m: float = 3.0,
) -> None:
    if cm is None:
        return
    res = cm["res"]
    ox, oy = cm["ox"], cm["oy"]
    w, h = cm["w"], cm["h"]
    grid = cm["grid"]
    rx, ry, ryaw = rover_map

    c0 = max(0, int(math.floor((rx - window_m - ox) / res)))
    c1 = min(w, int(math.ceil((rx + window_m - ox) / res)))
    r0 = max(0, int(math.floor((ry - window_m - oy) / res)))
    r1 = min(h, int(math.ceil((ry + window_m - oy) / res)))
    if c1 <= c0 or r1 <= r0:
        return

    crop = grid[r0:r1, c0:c1]
    rgb = np.zeros((crop.shape[0], crop.shape[1], 3), dtype=np.uint8)
    rgb[crop < 0] = (150, 150, 155)
    rgb[crop == 0] = (245, 245, 245)
    infl = (crop > 0) & (crop < 99)
    if np.any(infl):
        t = crop[infl].astype(np.float32) / 99.0
        rgb[infl, 0] = 255
        rgb[infl, 1] = np.clip(255 - (t * 200).astype(np.int32), 55, 255).astype(np.uint8)
        rgb[infl, 2] = np.clip(180 - (t * 180).astype(np.int32), 0, 180).astype(np.uint8)
    rgb[crop == 99] = (200, 0, 200)
    rgb[crop >= 100] = (20, 20, 20)

    ext = [ox + c0 * res, ox + c1 * res, oy + r0 * res, oy + r1 * res]
    fig, ax = plt.subplots(figsize=(5.5, 5.5), dpi=120)
    ax.imshow(rgb, origin="lower", extent=ext)
    if plan_map:
        ax.plot([p[0] for p in plan_map], [p[1] for p in plan_map], color="lime", linewidth=2.0, label="Global plan")
    c, s = math.cos(ryaw), math.sin(ryaw)
    corners = [(half_l, half_w), (half_l, -half_w), (-half_l, -half_w), (-half_l, half_w), (half_l, half_w)]
    fx = [rx + c * lx - s * ly for lx, ly in corners]
    fy = [ry + s * lx + c * ly for lx, ly in corners]
    ax.plot(fx, fy, color="cyan", linewidth=2.0, label="Footprint")
    ax.arrow(rx, ry, 0.4 * c, 0.4 * s, head_width=0.1, color="yellow")
    ax.scatter([goal_map[0]], [goal_map[1]], c="blue", marker="*", s=120, zorder=6, label="Goal")
    ax.set_xlim(rx - window_m, rx + window_m)
    ax.set_ylim(ry - window_m, ry + window_m)
    ax.set_aspect("equal", adjustable="box")
    ax.set_title(title, fontsize=9)
    ax.legend(loc="upper right", fontsize=7)
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)


def plot_corner_trace(
    trace_rows: list[dict[str, Any]],
    recovery_ts: list[float],
    target_goal_idx: int,
    title: str,
    out_png: Path,
) -> None:
    rows = [r for r in trace_rows if r["goal_idx"] == target_goal_idx]
    if not rows:
        rows = trace_rows
    if not rows:
        return
    ts = np.array([r["sim_t"] for r in rows], dtype=np.float64)
    t_rel = ts - ts[0]
    vs = np.array([r["cmd_v"] for r in rows], dtype=np.float64)
    ws = np.array([r["cmd_w"] for r in rows], dtype=np.float64)
    herr_deg = np.degrees(np.array([r["plan_heading_err_rad"] for r in rows], dtype=np.float64))
    clrs = np.array([r["footprint_clr_mm"] for r in rows], dtype=np.float64)
    rec_rel = [rt - ts[0] for rt in recovery_ts if ts[0] <= rt <= ts[-1]]

    fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True, dpi=130)
    axes[0].plot(t_rel, vs, color="#1f77b4", label="cmd_v (m/s)")
    axes[0].set_ylabel("v (m/s)")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc="upper right", fontsize=8)

    axes[1].plot(t_rel, ws, color="#ff7f0e", label="cmd_w (rad/s)")
    axes[1].set_ylabel("w (rad/s)")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc="upper right", fontsize=8)

    axes[2].plot(t_rel, herr_deg, color="#2ca02c", label="Plan heading err (deg)")
    ax2_r = axes[2].twinx()
    ax2_r.plot(t_rel, clrs, color="#9467bd", alpha=0.7, linestyle="--", label="Footprint clr (mm)")
    ax2_r.axhline(20.0, color="red", linestyle=":", linewidth=1.0)
    ax2_r.set_ylabel("Clearance (mm)", color="#9467bd")
    axes[2].set_ylabel("Heading err (deg)")
    axes[2].set_xlabel(f"Sim time in G{target_goal_idx} (s)")
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(loc="upper left", fontsize=8)
    ax2_r.legend(loc="upper right", fontsize=8)

    for ax in axes:
        for rr in rec_rel:
            ax.axvline(rr, color="red", linestyle="--", alpha=0.55, linewidth=1.0)

    fig.suptitle(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)


class NavStackCpuSampler:
    """Samples CPU core-equivalents for Nav2 + slam_toolbox + EKF processes every ~1 s."""

    def __init__(self) -> None:
        self._procs: dict[int, tuple[psutil.Process, str]] = {}
        self.samples_total_cores: list[float] = []
        self.samples_by_group: dict[str, list[float]] = {"nav2": [], "slam": [], "ekf": []}
        self._last_sample_t = 0.0
        self._primed = False

    @staticmethod
    def _classify(cmdline: str) -> str | None:
        if not any(pat in cmdline for pat in NAV_STACK_PROCS):
            return None
        if "async_slam_toolbox" in cmdline:
            return "slam"
        if "ekf_node" in cmdline:
            return "ekf"
        return "nav2"

    def _refresh(self) -> None:
        alive: set[int] = set()
        for p in psutil.process_iter(["pid", "cmdline"]):
            try:
                cmd = " ".join(p.info["cmdline"] or [])
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                continue
            grp = self._classify(cmd)
            if grp is None:
                continue
            pid = p.info["pid"]
            alive.add(pid)
            if pid not in self._procs:
                try:
                    p.cpu_percent(interval=None)
                    self._procs[pid] = (p, grp)
                except (psutil.NoSuchProcess, psutil.AccessDenied):
                    pass
        for pid in list(self._procs.keys()):
            if pid not in alive:
                self._procs.pop(pid, None)

    def maybe_sample(self, now_wall: float) -> None:
        if now_wall - self._last_sample_t < 1.0:
            return
        self._last_sample_t = now_wall
        self._refresh()
        if not self._primed:
            self._primed = True
            return
        totals = {"nav2": 0.0, "slam": 0.0, "ekf": 0.0}
        for pid, (proc, grp) in list(self._procs.items()):
            try:
                totals[grp] += proc.cpu_percent(interval=None) / 100.0
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                self._procs.pop(pid, None)
        total_cores = sum(totals.values())
        self.samples_total_cores.append(total_cores)
        for k, v in totals.items():
            self.samples_by_group[k].append(v)

    def summary(self) -> dict[str, Any]:
        arr = np.array(self.samples_total_cores, dtype=np.float64)
        if arr.size == 0:
            return {"samples": 0, "mean_cores": 0.0, "p95_cores": 0.0, "max_cores": 0.0, "by_group_mean_cores": {}}
        by_grp = {k: round(float(np.mean(v)), 4) if v else 0.0 for k, v in self.samples_by_group.items()}
        return {
            "samples": int(arr.size),
            "mean_cores": round(float(np.mean(arr)), 4),
            "p95_cores": round(float(np.percentile(arr, 95)), 4),
            "max_cores": round(float(np.max(arr)), 4),
            "by_group_mean_cores": by_grp,
        }


def plot_path_vs_gt(
    gt: OccupancyMap,
    gt_path_xy: list[tuple[float, float]],
    start_xy: tuple[float, float],
    goals_world: list[tuple[float, float, float]],
    goal_statuses: list[str],
    title: str,
    out_png: Path,
) -> None:
    h, w = gt.occ.shape
    x0, x1 = gt.origin_x, gt.origin_x + w * gt.resolution
    y0, y1 = gt.origin_y, gt.origin_y + h * gt.resolution

    fig, ax = plt.subplots(figsize=(10, 6), dpi=140)
    ax.imshow(gt.raw, cmap="gray", origin="upper", extent=[x0, x1, y0, y1], vmin=0, vmax=255)
    if gt_path_xy:
        ax.plot([p[0] for p in gt_path_xy], [p[1] for p in gt_path_xy], color="#1f77b4", linewidth=2.0, label="GT trajectory")
    ax.scatter([start_xy[0]], [start_xy[1]], c="lime", edgecolors="black", s=70, zorder=5, label="Start")
    for idx, (gx, gy, _gyaw) in enumerate(goals_world):
        st = goal_statuses[idx] if idx < len(goal_statuses) else "skipped"
        color = "#2ca02c" if st == "reached" else ("#d62728" if st in ("failed", "timeout", "stuck") else "#ff7f0e")
        ax.scatter([gx], [gy], c=color, edgecolors="black", s=65, zorder=6)
        ax.annotate(
            f"G{idx+1}", (gx, gy), textcoords="offset points", xytext=(4, 4), fontsize=8, color="yellow",
            bbox=dict(boxstyle="round,pad=0.15", fc="black", alpha=0.6),
       )
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_title(title, fontsize=10)
    ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)


def extract_log_diagnostics(
    sim_log_path: Path,
    goal_records: list[dict[str, Any]],
    goals_map: list[tuple[float, float, float]],
) -> tuple[int, int, list[str], dict[int, dict[str, Any]]]:
    if not sim_log_path.is_file():
        return 0, 0, [], {}
    text = sim_log_path.read_text(encoding="utf-8", errors="ignore")
    plan_fails = len(re.findall(r"(Failed to create a plan|GridBased: failed|Unable to create path|Planner failed)", text, re.IGNORECASE))
    beh_calls = len(re.findall(r"(Running spin|Running backup|Running wait|Executing spin|Executing backup)", text, re.IGNORECASE))
    planner_lines: list[str] = []
    per_goal: dict[int, dict[str, Any]] = {g["idx"]: {"count": 0, "causes": []} for g in goal_records}

    last_smac_err = ""
    coord_re = re.compile(r"failed to generate a valid path to \(([-0-9.]+),\s*([-0-9.]+)\)")
    for ln in text.splitlines():
        if "[planner_server]" not in ln:
            continue
        if "[WARN]" in ln or "[ERROR]" in ln:
            planner_lines.append(ln.strip())
        if "GridBased:" in ln:
            last_smac_err = ln.split("GridBased:", 1)[1].strip()
        m = coord_re.search(ln)
        if m:
            px, py = float(m.group(1)), float(m.group(2))
            best_g = None
            best_d = 99.0
            for gi, (mx, my, _) in enumerate(goals_map, 1):
                d = math.hypot(px - mx, py - my)
                if d < best_d:
                    best_d, best_g = d, gi
            if best_g is not None and best_g in per_goal and best_d < 0.25:
                per_goal[best_g]["count"] += 1
                cause = last_smac_err or "planner_failed"
                if cause not in per_goal[best_g]["causes"]:
                    per_goal[best_g]["causes"].append(cause)
    return plan_fails, beh_calls, planner_lines[:30], per_goal


def compute_plan_heading_err(plan_map: list[tuple[float, float]], rover_map: tuple[float, float, float]) -> float:
    if len(plan_map) < 2:
        return 0.0
    rx, ry, ryaw = rover_map
    # Find nearest plan point, then look ~0.5 m ahead along plan
    dists = [math.hypot(px - rx, py - ry) for px, py in plan_map]
    i0 = int(np.argmin(dists))
    target = plan_map[-1]
    for j in range(i0 + 1, len(plan_map)):
        if math.hypot(plan_map[j][0] - rx, plan_map[j][1] - ry) >= 0.5:
            target = plan_map[j]
            break
    ang = math.atan2(target[1] - ry, target[0] - rx)
    return wrap_angle(ang - ryaw)


def run_navigation(
    args: argparse.Namespace,
    ws_dir: Path,
    run_dir: Path,
    world_spec: dict[str, Any],
    goals_world: list[tuple[float, float, float]],
    gt: OccupancyMap,
    edt_m: np.ndarray,
    chassis_l: float,
    chassis_w: float,
    wheel_outer_y: float,
) -> dict[str, Any]:
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, Twist
    from nav2_msgs.action import NavigateToPose
    from nav2_msgs.msg import BehaviorTreeLog
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
    from rosgraph_msgs.msg import Clock

    start_pose = tuple(float(v) for v in world_spec["start"])
    goals_map = [world_to_map_pose(gx, gy, gyaw, start_pose) for gx, gy, gyaw in goals_world]
    fp_pts = build_footprint_sample_pts(chassis_l, chassis_w, wheel_outer_y)
    half_l, half_w = chassis_l / 2.0, chassis_w / 2.0

    rclpy.init()
    node = Node("nav_test_runner")
    state: dict[str, Any] = {
        "gt_pose": None,  # (x, y, yaw)
        "ekf_pose": (0.0, 0.0, 0.0),
        "cmd_vel": (0.0, 0.0),
        "sim_t": None,
        "map_received": False,
        "global_costmap": None,
        "plan_map": [],
        "active_bt_node": "idle",
        "cur_goal_idx": 0,
        "nav_active": False,
    }

    # >=20 Hz GT samples for true-footprint clearance & replay
    gt_samples_t: list[float] = []
    gt_samples_x: list[float] = []
    gt_samples_y: list[float] = []
    gt_samples_yaw: list[float] = []
    gt_samples_gidx: list[int] = []
    gt_samples_clr_m: list[float] = []
    gt_samples_ctr_m: list[float] = []
    gt_samples_touch: list[bool] = []
    last_gt_sample_t = -1.0

    # Plan snapshots for replay (world frame)
    plans_t: list[float] = []
    plans_offsets: list[int] = [0]
    plans_xy_flat: list[tuple[float, float]] = []

    # 10 Hz diagnostic trace
    trace_rows: list[dict[str, Any]] = []
    last_trace_t = -1.0
    recovery_ts: list[float] = []
    saved_recovery_imgs = 0

    h_gt, w_gt = gt.occ.shape

    def _on_gt(msg: PoseStamped) -> None:
        nonlocal last_gt_sample_t
        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        yaw = yaw_from_quat(msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w)
        state["gt_pose"] = (x, y, yaw)
        cur_t = state["sim_t"]
        if state["nav_active"] and cur_t is not None and (cur_t - last_gt_sample_t >= 0.04 or last_gt_sample_t < 0):
            last_gt_sample_t = cur_t
            fp_clr = footprint_clearance_single(x, y, yaw, fp_pts, gt, edt_m)
            col = int(math.floor((x - gt.origin_x) / gt.resolution))
            row = (h_gt - 1) - int(math.floor((y - gt.origin_y) / gt.resolution))
            ctr_clr = float(edt_m[row, col]) if (0 <= row < h_gt and 0 <= col < w_gt) else 0.0
            gt_samples_t.append(cur_t)
            gt_samples_x.append(x)
            gt_samples_y.append(y)
            gt_samples_yaw.append(yaw)
            gt_samples_gidx.append(state["cur_goal_idx"])
            gt_samples_clr_m.append(fp_clr)
            gt_samples_ctr_m.append(ctr_clr)
            gt_samples_touch.append(fp_clr < TOUCH_THRESH_M)

    def _on_ekf(msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        state["ekf_pose"] = (float(p.x), float(p.y), yaw_from_quat(q.x, q.y, q.z, q.w))

    def _on_cmd(msg: Twist) -> None:
        state["cmd_vel"] = (float(msg.linear.x), float(msg.angular.z))

    def _on_clock(msg: Clock) -> None:
        state["sim_t"] = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9

    def _on_map(_msg: OccupancyGrid) -> None:
        state["map_received"] = True

    def _on_global_costmap(msg: OccupancyGrid) -> None:
        w = int(msg.info.width)
        h = int(msg.info.height)
        if w > 0 and h > 0:
            grid = np.array(msg.data, dtype=np.int16).reshape((h, w))
            state["global_costmap"] = {
                "grid": grid,
                "w": w,
                "h": h,
                "res": float(msg.info.resolution),
                "ox": float(msg.info.origin.position.x),
                "oy": float(msg.info.origin.position.y),
            }

    def _on_plan(msg: NavPath) -> None:
        pts_m = [(float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses]
        state["plan_map"] = pts_m
        cur_t = state["sim_t"]
        if state["nav_active"] and cur_t is not None and pts_m:
            if not plans_t or cur_t - plans_t[-1] >= 0.45:
                stride = max(1, len(pts_m) // 80)
                sub = pts_m[::stride]
                if sub[-1] != pts_m[-1]:
                    sub.append(pts_m[-1])
                plans_t.append(cur_t)
                for mx, my in sub:
                    plans_xy_flat.append(map_to_world_xy(mx, my, start_pose))
                plans_offsets.append(len(plans_xy_flat))

    def _on_bt_log(msg: BehaviorTreeLog) -> None:
        for ev in msg.event_log:
            if ev.current_status == "RUNNING":
                state["active_bt_node"] = str(ev.node_name)

    cm_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(PoseStamped, "/ground_truth/pose", _on_gt, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odometry/filtered", _on_ekf, qos_profile_sensor_data)
    node.create_subscription(Twist, "/cmd_vel", _on_cmd, 10)
    node.create_subscription(Clock, "/clock", _on_clock, qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, "/map", _on_map, 10)
    node.create_subscription(OccupancyGrid, "/global_costmap/costmap", _on_global_costmap, cm_qos)
    node.create_subscription(NavPath, "/plan", _on_plan, 10)
    node.create_subscription(BehaviorTreeLog, "/behavior_tree_log", _on_bt_log, 10)
    action_client = ActionClient(node, NavigateToPose, "navigate_to_pose")

    cpu_sampler = NavStackCpuSampler()
    goal_records: list[dict[str, Any]] = []
    total_recoveries = 0
    stuck_any = False
    run_error = ""
    sim_t_start = 0.0
    sim_t_end = 0.0
    wall_t_start = 0.0
    wall_t_end = 0.0
    map_saved = False

    def _maybe_log_trace(recov_count: int) -> None:
        nonlocal last_trace_t
        cur_t = state["sim_t"]
        gt_p = state["gt_pose"]
        if cur_t is None or gt_p is None:
            return
        if last_trace_t >= 0 and cur_t - last_trace_t < 0.10:
            return
        last_trace_t = cur_t
        rover_m = world_to_map_pose(gt_p[0], gt_p[1], gt_p[2], start_pose)
        herr = compute_plan_heading_err(state["plan_map"], rover_m)
        clr_mm = (gt_samples_clr_m[-1] * 1000.0) if gt_samples_clr_m else 0.0
        ekf_p = state["ekf_pose"]
        cv, cw = state["cmd_vel"]
        trace_rows.append({
            "sim_t": round(cur_t, 3),
            "goal_idx": state["cur_goal_idx"],
            "gt_x": round(gt_p[0], 4),
            "gt_y": round(gt_p[1], 4),
            "gt_yaw": round(gt_p[2], 4),
            "ekf_x": round(ekf_p[0], 4),
            "ekf_y": round(ekf_p[1], 4),
            "ekf_yaw": round(ekf_p[2], 4),
            "cmd_v": round(cv, 4),
            "cmd_w": round(cw, 4),
            "active_bt": state["active_bt_node"],
            "plan_heading_err_rad": round(herr, 4),
            "recoveries": recov_count,
            "footprint_clr_mm": round(clr_mm, 1),
        })

    try:
        wait_dl = time.monotonic() + 60.0
        while time.monotonic() < wait_dl:
            rclpy.spin_once(node, timeout_sec=0.1)
            if state["sim_t"] is not None and state["gt_pose"] is not None and state["map_received"] and action_client.server_is_ready():
                break
        if state["sim_t"] is None or state["gt_pose"] is None:
            raise RuntimeError("Timed out waiting for /clock or /ground_truth/pose")
        if not state["map_received"]:
            raise RuntimeError("Timed out waiting for live SLAM /map")
        if not action_client.server_is_ready():
            raise RuntimeError("Timed out waiting for Nav2 navigate_to_pose action server")

        t_warmup = state["sim_t"]
        while state["sim_t"] - t_warmup < 2.0:
            rclpy.spin_once(node, timeout_sec=0.05)

        sim_t_start = state["sim_t"]
        wall_t_start = time.monotonic()
        state["nav_active"] = True
        cpu_sampler.maybe_sample(wall_t_start)

        consecutive_fails = 0
        for idx, ((mx, my, myaw), (wx, wy, _wyaw)) in enumerate(zip(goals_map, goals_world)):
            state["cur_goal_idx"] = idx + 1
            goal_msg = NavigateToPose.Goal()
            goal_msg.pose.header.frame_id = "map"
            goal_msg.pose.header.stamp = node.get_clock().now().to_msg()
            goal_msg.pose.pose.position.x = mx
            goal_msg.pose.pose.position.y = my
            qx, qy, qz, qw = quat_from_yaw(myaw)
            goal_msg.pose.pose.orientation.x = qx
            goal_msg.pose.pose.orientation.y = qy
            goal_msg.pose.pose.orientation.z = qz
            goal_msg.pose.pose.orientation.w = qw

            goal_recov = 0

            def _fb_cb(fb_msg: Any) -> None:
                nonlocal goal_recov, saved_recovery_imgs
                r = int(fb_msg.feedback.number_of_recoveries)
                if r > goal_recov:
                    goal_recov = r
                    cur_t = state["sim_t"] or sim_t_start
                    recovery_ts.append(cur_t)
                    if saved_recovery_imgs < 10 and state["gt_pose"] is not None:
                        saved_recovery_imgs += 1
                        gt_p = state["gt_pose"]
                        rm = world_to_map_pose(gt_p[0], gt_p[1], gt_p[2], start_pose)
                        out_p = run_dir / f"recovery_{saved_recovery_imgs:02d}_G{idx+1}_t{cur_t - sim_t_start:.1f}s.png"
                        save_costmap_crop(
                            state["global_costmap"], rm, state["plan_map"], (mx, my, myaw),
                            half_l, half_w,
                            f"Recov #{saved_recovery_imgs} G{idx+1} t={cur_t - sim_t_start:.1f}s bt={state['active_bt_node']}",
                            out_p,
                       )

            send_future = action_client.send_goal_async(goal_msg, feedback_callback=_fb_cb)
            g_t0 = state["sim_t"]
            while not send_future.done():
                rclpy.spin_once(node, timeout_sec=0.02)
                cpu_sampler.maybe_sample(time.monotonic())
                _maybe_log_trace(total_recoveries + goal_recov)
                if state["sim_t"] - g_t0 > 15.0:
                    break

            if not send_future.done():
                goal_records.append({"idx": idx + 1, "world_xy": [round(wx, 2), round(wy, 2)], "status": "failed", "reason": "send_timeout", "sim_s": 15.0, "recoveries": 0})
                consecutive_fails += 1
                if consecutive_fails >= 2:
                    break
                continue

            goal_handle = send_future.result()
            if not goal_handle or not goal_handle.accepted:
                goal_records.append({"idx": idx + 1, "world_xy": [round(wx, 2), round(wy, 2)], "status": "failed", "reason": "rejected", "sim_s": 0.0, "recoveries": 0})
                consecutive_fails += 1
                if consecutive_fails >= 2:
                    break
                continue

            res_future = goal_handle.get_result_async()
            last_move_xy = (state["gt_pose"][0], state["gt_pose"][1])
            last_move_t = state["sim_t"]
            status_str = "unknown"
            reason = ""

            while not res_future.done():
                rclpy.spin_once(node, timeout_sec=0.02)
                cpu_sampler.maybe_sample(time.monotonic())
                _maybe_log_trace(total_recoveries + goal_recov)
                cur_t = state["sim_t"]
                cur_xy = (state["gt_pose"][0], state["gt_pose"][1])
                if math.hypot(cur_xy[0] - last_move_xy[0], cur_xy[1] - last_move_xy[1]) >= 0.05:
                    last_move_xy = cur_xy
                    last_move_t = cur_t

                if cur_t - last_move_t > args.stuck_timeout_s:
                    stuck_any = True
                    status_str = "stuck"
                    reason = f"stationary>{args.stuck_timeout_s:.0f}s"
                    cancel_f = goal_handle.cancel_goal_async()
                    c_dl = time.monotonic() + 5.0
                    while not cancel_f.done() and time.monotonic() < c_dl:
                        rclpy.spin_once(node, timeout_sec=0.05)
                    break

                if cur_t - g_t0 > args.goal_timeout_s:
                    status_str = "timeout"
                    reason = f"timeout>{args.goal_timeout_s:.0f}s"
                    cancel_f = goal_handle.cancel_goal_async()
                    c_dl = time.monotonic() + 5.0
                    while not cancel_f.done() and time.monotonic() < c_dl:
                        rclpy.spin_once(node, timeout_sec=0.05)
                    break

            if status_str == "unknown" and res_future.done():
                res = res_future.result()
                if res.status == GoalStatus.STATUS_SUCCEEDED:
                    status_str = "reached"
                    consecutive_fails = 0
                else:
                    status_str = "failed"
                    reason = f"action_status={res.status}"
                    consecutive_fails += 1
            else:
                consecutive_fails += 1

            # Per-goal true-footprint clearance, GT goal verification & costmap diagnostics
            g_clrs = [c for c, gi in zip(gt_samples_clr_m, gt_samples_gidx) if gi == idx + 1]
            g_touches = sum(1 for t, gi in zip(gt_samples_touch, gt_samples_gidx) if gi == idx + 1 and t)
            g_min_mm = round(min(g_clrs) * 1000.0, 1) if g_clrs else None
            gt_end = state["gt_pose"]
            gt_err_m = math.hypot(gt_end[0] - wx, gt_end[1] - wy)
            gt_reached = (status_str == "reached") and (gt_err_m <= GT_GOAL_TOL_M)

            cm_diag = {}
            if status_str != "reached":
                gt_p = state["gt_pose"]
                rm = world_to_map_pose(gt_p[0], gt_p[1], gt_p[2], start_pose)
                cm_diag = {
                    "goal_cell": sample_costmap_cell(state["global_costmap"], mx, my),
                    "rover_cell": sample_costmap_cell(state["global_costmap"], rm[0], rm[1]),
                }

            total_recoveries += goal_recov
            rec_item: dict[str, Any] = {
                "idx": idx + 1,
                "world_xy": [round(wx, 2), round(wy, 2)],
                "status": status_str,
                "gt_reached": gt_reached,
                "gt_err_m": round(gt_err_m, 3),
                "reason": reason,
                "sim_s": round(state["sim_t"] - g_t0, 2),
                "recoveries": goal_recov,
                "min_fp_clr_mm": g_min_mm,
                "touch_samples": g_touches,
            }
            if cm_diag:
                rec_item["costmap_at_fail"] = cm_diag
            goal_records.append(rec_item)
            if consecutive_fails >= 2:
                run_error = f"aborted after 2 consecutive goal failures at G{idx+1} ({reason})"
                break

        state["nav_active"] = False
        sim_t_end = state["sim_t"]
        wall_t_end = time.monotonic()

        saver_res = subprocess.run(
            [
                "ros2", "run", "nav2_map_server", "map_saver_cli",
                "-f", str(run_dir / "map"),
                "--ros-args", "-p", "use_sim_time:=true", "-p", "save_map_timeout:=10.0",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=25,
       )
        (run_dir / "map_saver.log").write_text(saver_res.stdout, encoding="utf-8")
        if saver_res.returncode == 0 and (run_dir / "map.pgm").is_file():
            map_saved = True
            with Image.open(run_dir / "map.pgm") as img:
                img.save(run_dir / "map.png", format="PNG")
    except Exception as exc:
        run_error = str(exc)
        sim_t_end = state["sim_t"] or sim_t_start
        wall_t_end = time.monotonic()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    # Path length & speed
    path_len_m = 0.0
    for i in range(1, len(gt_samples_x)):
        path_len_m += math.hypot(gt_samples_x[i] - gt_samples_x[i - 1], gt_samples_y[i] - gt_samples_y[i - 1])
    total_sim_s = max(0.0, sim_t_end - sim_t_start)
    total_wall_s = max(1e-6, wall_t_end - wall_t_start)
    avg_speed_mps = (path_len_m / total_sim_s) if total_sim_s > 0.1 else 0.0
    rtf = total_sim_s / total_wall_s if total_sim_s > 0.0 else 0.0

    min_fp_clr_mm = round(min(gt_samples_clr_m) * 1000.0, 1) if gt_samples_clr_m else None
    min_center_clear_m = round(min(gt_samples_ctr_m), 3) if gt_samples_ctr_m else None
    touch_samples_total = int(sum(1 for t in gt_samples_touch if t))
    wall_collision = touch_samples_total > 0
    collision_flag = wall_collision or stuck_any
    goals_nav2 = sum(1 for g in goal_records if g["status"] == "reached")
    goals_gt = sum(1 for g in goal_records if g.get("gt_reached", False))
    goals_reached = goals_gt

    # Save 10 Hz trace CSV & corner_trace.png
    if trace_rows:
        with (run_dir / "trace_10hz.csv").open("w", newline="", encoding="utf-8") as fh:
            writer = csv.DictWriter(fh, fieldnames=list(trace_rows[0].keys()))
            writer.writeheader()
            writer.writerows(trace_rows)
        # Plot G2 by default (or goal with max recoveries if G2 missing)
        target_g = 2 if any(r["goal_idx"] == 2 for r in trace_rows) else (trace_rows[0]["goal_idx"] or 1)
        plot_corner_trace(
            trace_rows, recovery_ts, target_g,
            f"{args.world_id}_s{args.world_seed} [{args.controller}] G{target_g} trace (red dashed = recovery)",
            run_dir / "corner_trace.png",
       )

    # Save replay.npz
    np.savez_compressed(
        run_dir / "replay.npz",
        world_id=np.array(args.world_id),
        world_seed=np.array(args.world_seed),
        controller=np.array(args.controller),
        chassis_l=np.array(chassis_l),
        chassis_w=np.array(chassis_w),
        wheel_outer_y=np.array(wheel_outer_y),
        gt_t=np.array(gt_samples_t, dtype=np.float64),
        gt_x=np.array(gt_samples_x, dtype=np.float64),
        gt_y=np.array(gt_samples_y, dtype=np.float64),
        gt_yaw=np.array(gt_samples_yaw, dtype=np.float64),
        gt_goal_idx=np.array(gt_samples_gidx, dtype=np.int32),
        gt_touch=np.array(gt_samples_touch, dtype=bool),
        gt_clr_mm=np.array([c * 1000.0 for c in gt_samples_clr_m], dtype=np.float64),
        trace_t=np.array([r["sim_t"] for r in trace_rows], dtype=np.float64),
        trace_v=np.array([r["cmd_v"] for r in trace_rows], dtype=np.float64),
        trace_w=np.array([r["cmd_w"] for r in trace_rows], dtype=np.float64),
        trace_recov=np.array([r["recoveries"] for r in trace_rows], dtype=np.int32),
        goals_world=np.array(goals_world, dtype=np.float64),
        plans_t=np.array(plans_t, dtype=np.float64),
        plans_offsets=np.array(plans_offsets, dtype=np.int32),
        plans_xy=np.array(plans_xy_flat, dtype=np.float64) if plans_xy_flat else np.zeros((0, 2), dtype=np.float64),
        recovery_t=np.array(recovery_ts, dtype=np.float64),
   )

    return {
        "goals_reached": goals_gt,
        "goals_gt": goals_gt,
        "goals_nav2": goals_nav2,
        "goals_total": len(goals_world),
        "goal_records": goal_records,
        "total_sim_s": round(total_sim_s, 2),
        "total_wall_s": round(total_wall_s, 2),
        "rtf": round(rtf, 3),
        "path_length_m": round(path_len_m, 2),
        "avg_speed_mps": round(avg_speed_mps, 3),
        "recoveries_bt": total_recoveries,
        "min_footprint_clearance_mm": min_fp_clr_mm,
        "touch_samples": touch_samples_total,
        "gt_samples_count": len(gt_samples_t),
        "min_center_clearance_m": min_center_clear_m,
        "wall_collision": wall_collision,
        "stuck": stuck_any,
        "collision_flag": collision_flag,
        "recovery_costmap_imgs": saved_recovery_imgs,
        "cpu": cpu_sampler.summary(),
        "map_saved": map_saved,
        "gt_path_xy": list(zip(gt_samples_x, gt_samples_y)),
        "error": run_error,
    }


def rescore_run_dir(run_dir: Path, tol_m: float = GT_GOAL_TOL_M) -> dict[str, Any]:
    """Offline GT-verified goal rescore from an existing run's nav_result.json and trace_10hz.csv."""
    res = json.loads((run_dir / "nav_result.json").read_text(encoding="utf-8"))
    with (run_dir / "trace_10hz.csv").open("r", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    by_g: dict[int, list[dict[str, str]]] = {}
    for row in rows:
        by_g.setdefault(int(row["goal_idx"]), []).append(row)
    diffs: list[dict[str, Any]] = []
    goals_nav2 = 0
    goals_gt = 0
    for g in res["goal_records"]:
        idx = int(g["idx"])
        gx, gy = float(g["world_xy"][0]), float(g["world_xy"][1])
        gr = by_g.get(idx, [])
        gt_err = math.hypot(float(gr[-1]["gt_x"]) - gx, float(gr[-1]["gt_y"]) - gy) if gr else float("inf")
        ok_nav2 = g["status"] == "reached"
        ok_gt = ok_nav2 and (gt_err <= tol_m)
        goals_nav2 += int(ok_nav2)
        goals_gt += int(ok_gt)
        if ok_nav2 != ok_gt:
            diffs.append({"idx": idx, "status": g["status"], "gt_err_m": round(gt_err, 3)})
    return {
        "run_dir": str(run_dir),
        "goals_gt": goals_gt,
        "goals_nav2": goals_nav2,
        "goals_total": int(res["goals_total"]),
        "differing_goals": diffs,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Nav2 benchmark test runner (reads world YAML & GT pose).")
    parser.add_argument("--rescore", type=Path, default=None, help="Offline GT-verified goal rescore of an existing run dir.")
    parser.add_argument("--world-id", choices=("corridor_long", "zigzag", "loop", "mine_combined", "mine_combined_video"))
    parser.add_argument("--world-seed", type=int)
    parser.add_argument("--controller", default="rpp", choices=("rpp", "mppi"))
    parser.add_argument("--goals", default="", help="Optional semicolon-separated 'x,y[,yaw]' world goals.")
    parser.add_argument("--goal-timeout-s", type=float, default=120.0)
    parser.add_argument("--stuck-timeout-s", type=float, default=20.0)
    parser.add_argument("--gui", action="store_true", help="Launch Gazebo with GUI.")
    parser.add_argument("--gas", action="store_true", help="Enable sim-only gas_sim_node.")
    parser.add_argument("--gas-profile", default="NIOSH_OSHA", choices=("NIOSH_OSHA", "DGMS_CMR"))
    parser.add_argument("--gas-prewarmed", default="true", choices=("true", "false"))
    parser.add_argument("--cliff-guard", default="true", choices=("true", "false"))
    parser.add_argument("--look", action="store_true", help="Enable  dark mine-look world and rover headlamp.")
    parser.add_argument("--look-open-top", action="store_true", help="Remove ceiling visual in look mode.")
    parser.add_argument("--video-cam", action="store_true", help="Enable optional chase camera sensor on /video_cam/image_raw.")
    parser.add_argument("--cad-visual", action="store_true", help="Use decimated merged CAD STL visual mesh.")
    parser.add_argument("--no-launch", action="store_true", help="Attach to an already-running stack.")
    parser.add_argument("--run-dir", default="", help="Optional output run directory.")
    args = parser.parse_args()
    if args.rescore is not None:
        out = rescore_run_dir(args.rescore.resolve())
        print(json.dumps(out, indent=2))
        return 0
    if not args.world_id or args.world_seed is None or not args.controller:
        parser.error("--world-id, --world-seed, and --controller are required unless --rescore is set.")

    ws_dir = Path(__file__).resolve().parents[1]
    rover_cfg = yaml.safe_load((ws_dir / "config" / "rover.yaml").read_text(encoding="utf-8"))
    sup_model = str(rover_cfg.get("rover", {}).get("support_model", {}).get("value", "wheeled"))
    if sup_model == "cad_tracked" and (ws_dir / "config" / "cad_rover.yaml").is_file():
        cad_cfg = yaml.safe_load((ws_dir / "config" / "cad_rover.yaml").read_text(encoding="utf-8"))
        chassis_l = float(cad_cfg["size"]["overall_length_m"])
        chassis_w = float(cad_cfg["size"]["overall_width_m"])
        wheel_outer_y = float(cad_cfg["tracks"]["separation_m"]) / 2.0 + float(cad_cfg["tracks"]["width_m"]) / 2.0
    else:
        chassis_l = float(rover_cfg["chassis"]["length_m"]["value"])
        chassis_w = float(rover_cfg["chassis"]["width_m"]["value"])
        track_sep = float(rover_cfg["drivetrain"]["track_separation_m"]["value"])
        wheel_r = float(rover_cfg["drivetrain"]["wheel_radius_m"]["value"])
        wheel_outer_y = track_sep / 2.0 + wheel_r
    goal_audit_erosion_m = float(
        rover_cfg.get("nav", {}).get("goal_audit_erosion_radius_m", {}).get("value", 0.5436)
   )

    world_yaml = ws_dir / "worlds" / f"{args.world_id}_s{args.world_seed}.world.yaml"
    if not world_yaml.is_file():
        subprocess.run(
            ["ros2", "run", "rover_worlds", "gen_world", "--world-id", args.world_id, "--seed", str(args.world_seed)],
            check=True,
       )
    world_spec = yaml.safe_load(world_yaml.read_text(encoding="utf-8"))
    goals_world = (
        parse_goals_arg(args.goals)
        if args.goals.strip()
        else build_goals_from_world(world_spec, hazard_erosion_m=goal_audit_erosion_m)
   )

    gt_yaml = ws_dir / "worlds" / f"{args.world_id}_s{args.world_seed}_gt_map.yaml"
    gt = load_occupancy_map(gt_yaml)
    edt_m = distance_transform_edt(~gt.occ) * gt.resolution

    if args.run_dir:
        run_dir = Path(args.run_dir).resolve()
    else:
        ts = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        run_dir = ws_dir / "runs" / f"nav_{args.world_id}_s{args.world_seed}_{args.controller}_{ts}"
    run_dir.mkdir(parents=True, exist_ok=True)
    sim_log_path = run_dir / "sim.log"

    if args.no_launch:
        res = run_navigation(args, ws_dir, run_dir, world_spec, goals_world, gt, edt_m, chassis_l, chassis_w, wheel_outer_y)
    else:
        cmd = [
            "ros2", "launch", "rover_bringup", "full_nav.launch.py",
            f"world_id:={args.world_id}",
            f"world_seed:={args.world_seed}",
            f"controller:={args.controller}",
            f"gui:={'true' if args.gui else 'false'}",
            f"cliff_guard:={args.cliff_guard}",
            f"gas:={'true' if args.gas else 'false'}",
            f"gas_profile:={args.gas_profile}",
            f"gas_prewarmed:={args.gas_prewarmed}",
            f"gas_csv_path:={run_dir / 'gas_sim.csv'}",
            f"look:={'true' if (args.look or args.look_open_top) else 'false'}",
            f"look_open_top:={'true' if args.look_open_top else 'false'}",
            f"video_cam:={'true' if args.video_cam else 'false'}",
            f"cad_visual:={'true' if args.cad_visual else 'false'}",
            f"workspace_dir:={ws_dir}",
        ]
        with managed_sim(cmd, sim_log_path):
            res = run_navigation(args, ws_dir, run_dir, world_spec, goals_world, gt, edt_m, chassis_l, chassis_w, wheel_outer_y)

    stray = [] if args.no_launch else ensure_clean(1.0)
    start_pose = tuple(float(v) for v in world_spec["start"])
    goals_map = [world_to_map_pose(gx, gy, gyaw, start_pose) for gx, gy, gyaw in goals_world]
    plan_fails, beh_log_calls, planner_lines, per_goal_pfails = extract_log_diagnostics(
        sim_log_path, res["goal_records"], goals_map
   )
    for g in res["goal_records"]:
        pf = per_goal_pfails.get(g["idx"], {"count": 0, "causes": []})
        g["planner_failures"] = pf["count"]
        g["planner_causes"] = pf["causes"]
    recoveries = max(int(res["recoveries_bt"]), beh_log_calls)

    gt_path_xy = res.pop("gt_path_xy")
    res["planner_failures"] = plan_fails
    res["planner_failure_lines"] = planner_lines
    res["recoveries"] = recoveries
    res["stray_processes"] = len(stray)
    res["world_id"] = args.world_id
    res["world_seed"] = args.world_seed
    res["controller"] = args.controller

    #  pit-aware reachable goal metric (keeps raw goals_gt/N unchanged)
    worlds_cfg = yaml.safe_load((ws_dir / "config" / "worlds.yaml").read_text(encoding="utf-8"))
    world_key = f"{args.world_id}_s{args.world_seed}"
    unreach_set = set(
        int(i) for i in worlds_cfg.get("pit_audit", {}).get("expected_unreachable", {}).get(world_key, [])
   )
    for idx_g, gspec in enumerate(world_spec.get("goals", []), start=1):
        if gspec.get("expected_unreachable", False):
            unreach_set.add(idx_g)
    reachable_total = sum(1 for i in range(1, int(res["goals_total"]) + 1) if i not in unreach_set)
    goals_gt_reachable = sum(
        1 for g in res["goal_records"] if g.get("gt_reached", False) and int(g["idx"]) not in unreach_set
   )
    res["expected_unreachable_goals"] = sorted(unreach_set)
    res["goals_reachable_total"] = reachable_total
    res["goals_gt_reachable"] = goals_gt_reachable

    goal_statuses = [g["status"] for g in res["goal_records"]]
    start_xy = (float(world_spec["start"][0]), float(world_spec["start"][1]))
    title = (
        f"{args.world_id}_s{args.world_seed} [{args.controller}] "
        f"goals_gt={res['goals_gt']}/{res['goals_total']} (nav2={res['goals_nav2']}/{res['goals_total']}) "
        f"t={res['total_sim_s']}s fp_clr={res['min_footprint_clearance_mm']}mm touch={res['touch_samples']} recov={recoveries}"
   )
    plot_path_vs_gt(gt, gt_path_xy, start_xy, goals_world, goal_statuses, title, run_dir / "path_vs_gt.png")

    replay_path = None
    try:
        replay_path = str(render_replay(run_dir))
    except Exception as exc:
        res["replay_error"] = str(exc)
    res["replay_path"] = replay_path

    write_manifest(
        run_dir / "manifest.json",
        ws_dir=ws_dir,
        world_id=args.world_id,
        world_seed=args.world_seed,
        fov_mode="360",
        extra={"controller": args.controller, "nav_result": "nav_result.json"},
   )
    scores: dict[str, Any] = {}
    if res["map_saved"]:
        sc = subprocess.run(
            ["python3", str(ws_dir / "tools" / "score_map.py"), "--run-dir", str(run_dir)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=60,
       )
        (run_dir / "score_map.log").write_text(sc.stdout, encoding="utf-8")
        if (run_dir / "scores.json").is_file():
            scores = json.loads((run_dir / "scores.json").read_text(encoding="utf-8"))

    pri = scores.get("primary", {})
    sec = scores.get("secondary", {})
    res["map_occ_iou_primary"] = pri.get("occ_iou")
    res["map_occ_iou_secondary"] = sec.get("occ_iou")
    res["map_free_iou_primary"] = pri.get("free_iou")

    (run_dir / "nav_result.json").write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")

    git = get_git_info(ws_dir)
    cpu = res["cpu"]
    sum_lines = [
        f"run: {run_dir.name}",
        f"world: {args.world_id} seed={args.world_seed} controller={args.controller}",
        f"commit: {git['commit_short']} dirty={git['dirty']}",
        f"goals_gt: {res['goals_gt']}/{res['goals_total']} (goals_nav2={res['goals_nav2']}/{res['goals_total']}, goals_gt_reachable={res['goals_gt_reachable']}/{res['goals_reachable_total']}) sim_s={res['total_sim_s']} wall_s={res['total_wall_s']} rtf={res['rtf']}",
        f"path_m: {res['path_length_m']} avg_speed_mps={res['avg_speed_mps']}",
        f"recoveries: {recoveries} (bt={res['recoveries_bt']}, log={beh_log_calls}) planner_fails={plan_fails}",
        f"fp_clearance_mm: {res['min_footprint_clearance_mm']} touch_samples(<20mm)={res['touch_samples']}/{res['gt_samples_count']} ctr_clr_m={res['min_center_clearance_m']}",
        f"collision: {res['collision_flag']} (wall_touch={res['wall_collision']}, stuck={res['stuck']})",
        f"cpu_cores: mean={cpu['mean_cores']} p95={cpu['p95_cores']} by_grp={cpu['by_group_mean_cores']}",
        f"map_iou: occ_pri={res['map_occ_iou_primary']} occ_sec={res['map_occ_iou_secondary']} free_pri={res['map_free_iou_primary']}",
        f"replay: {Path(replay_path).name if replay_path else 'NONE'} stray={len(stray)}",
    ]
    for g in res["goal_records"]:
        cm_txt = ""
        if "costmap_at_fail" in g:
            gc = g["costmap_at_fail"]["goal_cell"]["status"]
            rc = g["costmap_at_fail"]["rover_cell"]["status"]
            cm_txt = f" cm(goal={gc},rover={rc})"
        sum_lines.append(
            f"  G{g['idx']}: {g['status']} ({g['sim_s']}s, rec={g['recoveries']}, pf={g.get('planner_failures', 0)}, fp={g.get('min_fp_clr_mm')}mm, tch={g.get('touch_samples', 0)}) {g['reason']}{cm_txt}".rstrip()
       )
    if res["error"]:
        sum_lines.append(f"ERROR: {res['error']}")
    write_summary(run_dir / "summary.txt", sum_lines)

    print(
        f"NAV_RUN world={args.world_id}_s{args.world_seed} ctrl={args.controller} "
        f"goals_gt={res['goals_gt']}/{res['goals_total']} goals_gt_reachable={res['goals_gt_reachable']}/{res['goals_reachable_total']} "
        f"nav2={res['goals_nav2']}/{res['goals_total']} t={res['total_sim_s']}s "
        f"recov={recoveries} pfail={plan_fails} fp_clr={res['min_footprint_clearance_mm']}mm "
        f"touch={res['touch_samples']} col={res['collision_flag']} "
        f"cpu={cpu['mean_cores']}/{cpu['p95_cores']} rtf={res['rtf']} "
        f"replay={Path(replay_path).name if replay_path else 'NONE'} stray={len(stray)} run_dir={run_dir}"
   )
    return 0 if (res["goals_reached"] == res["goals_total"] and not res["collision_flag"] and len(stray) == 0) else 1


if __name__ == "__main__":
    sys.exit(main())
