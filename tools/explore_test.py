#!/usr/bin/env python3
"""Autonomous frontier exploration + return-home test harness.

Starts full_nav.launch.py with explore:=true and NO preset goals, waits until
/exploration/state reaches 'done' or 'failed' (or timeout), saves /map and
replay.mp4, and computes GT-only evaluation metrics (coverage, map IoU, path
length, time, recoveries, touches, falls, return-home GT error, goals
attempted/blacklisted, max map->base_link pose error vs GT, RTF, gas maps).
"""

from __future__ import annotations

import argparse
import csv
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
from scipy.ndimage import distance_transform_edt
import yaml

WS_DIR = Path(__file__).resolve().parents[1]
for _p in (WS_DIR / "tools", WS_DIR / "src" / "rover_worlds"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from make_replay import render_replay
from run_manifest import write_manifest
from score_map import load_occupancy_map, score_run, warp_slam_to_gt
from simctl import ensure_clean, find_stray_procs, managed_sim


def _quat_to_yaw(q: Any) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _footprint_clearance_mm(
    x: float,
    y: float,
    yaw: float,
    half_l: float,
    half_w: float,
    gt_dist_m: np.ndarray,
    origin_x: float,
    origin_y: float,
    res: float,
    h_px: int,
    w_px: int,
) -> float:
    c, s = math.cos(yaw), math.sin(yaw)
    min_m = 99.0
    # Sample 4 corners + 4 edge midpoints
    pts = (
        (half_l, half_w),
        (half_l, -half_w),
        (-half_l, -half_w),
        (-half_l, half_w),
        (half_l, 0.0),
        (-half_l, 0.0),
        (0.0, half_w),
        (0.0, -half_w),
   )
    for lx, ly in pts:
        wx = x + lx * c - ly * s
        wy = y + lx * s + ly * c
        col = int((wx - origin_x) / res)
        row = h_px - 1 - int((wy - origin_y) / res)
        if 0 <= row < h_px and 0 <= col < w_px:
            d = float(gt_dist_m[row, col])
            if d < min_m:
                min_m = d
    return min_m * 1000.0


def _compute_reachable_coverage(
    gt_yaml: Path,
    slam_yaml: Path,
    world_spec: dict[str, Any],
    start_xy: tuple[float, float],
    start_yaw: float,
    best_pose: tuple[float, float, float],
) -> float:
    """Compute coverage = known-free cells in aligned SLAM map / GT reachable free cells."""
    from collections import deque

    gt = load_occupancy_map(gt_yaml)
    slam = load_occupancy_map(slam_yaml)
    h, w = gt.free.shape

    # GT reachable free cells from start via 4-connected BFS on GT free space
    # (pits block reachability using the same pit footprint if present)
    reachable_mask = gt.free.copy()
    for pit in world_spec.get("features", {}).get("pits", []):
        px, py = float(pit["center"][0]), float(pit["center"][1])
        psx, psy = float(pit["size"][0]) + 0.60, float(pit["size"][1]) + 0.60
        c0 = max(0, int((px - psx / 2.0 - gt.origin_x) / gt.resolution))
        c1 = min(w, int((px + psx / 2.0 - gt.origin_x) / gt.resolution) + 1)
        r0 = max(0, h - 1 - int((py + psy / 2.0 - gt.origin_y) / gt.resolution))
        r1 = min(h, h - 1 - int((py - psy / 2.0 - gt.origin_y) / gt.resolution) + 1)
        reachable_mask[r0:r1, c0:c1] = False

    sc = int((start_xy[0] - gt.origin_x) / gt.resolution)
    sr = h - 1 - int((start_xy[1] - gt.origin_y) / gt.resolution)
    visited = np.zeros((h, w), dtype=bool)
    if 0 <= sr < h and 0 <= sc < w and reachable_mask[sr, sc]:
        q: deque[tuple[int, int]] = deque([(sr, sc)])
        visited[sr, sc] = True
        while q:
            r, c = q.popleft()
            for nr, nc in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
                if 0 <= nr < h and 0 <= nc < w and reachable_mask[nr, nc] and not visited[nr, nc]:
                    visited[nr, nc] = True
                    q.append((nr, nc))
    else:
        visited = gt.free.copy()

    dx, dy, dtheta = best_pose
    _s_occ, s_free = warp_slam_to_gt(slam, gt, start_xy[0] + dx, start_xy[1] + dy, start_yaw + dtheta)
    denom = int(np.count_nonzero(visited))
    if denom == 0:
        return 0.0
    covered = int(np.count_nonzero(s_free & visited))
    return float(covered) / float(denom)


def _angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


class ProcCpuMemProfiler:
    """Samples per-node CPU% (% of 1 logical core) and VmRSS [MB] from /proc for stack processes."""

    TARGETS = (
        ("slam_toolbox", "async_slam_toolbox_node"),
        ("nav2_container", "component_container_isolated"),
        ("ekf_node", "ekf_node"),
        ("frontier_explorer", "frontier_explorer"),
        ("cliff_detector", "cliff_detector"),
        ("velocity_guard", "velocity_guard"),
        ("scan_mask_node", "scan_mask_node"),
        ("odom_diagnostics", "odom_diagnostics"),
    )

    def __init__(self) -> None:
        self._clk_tck = float(os.sysconf("SC_CLK_TCK"))
        self._prev_ticks: dict[int, tuple[float, float]] = {}
        self._samples: dict[str, list[tuple[float, float]]] = {name: [] for name, _ in self.TARGETS}

    def sample(self) -> None:
        now = time.monotonic()
        for label, needle in self.TARGETS:
            res = subprocess.run(["pgrep", "-f", needle], capture_output=True, text=True)
            pids = [int(x) for x in res.stdout.split() if x.strip().isdigit()]
            total_cpu = 0.0
            total_rss_mb = 0.0
            got_cpu = False
            for pid in pids:
                if pid == os.getpid():
                    continue
                try:
                    stat_txt = Path(f"/proc/{pid}/stat").read_text(encoding="utf-8")
                    rparen = stat_txt.rfind(")")
                    fields = stat_txt[rparen + 2 :].split()
                    ticks = (int(fields[11]) + int(fields[12])) / self._clk_tck
                    if pid in self._prev_ticks:
                        prev_t, prev_ticks = self._prev_ticks[pid]
                        dt = now - prev_t
                        if dt > 0.1:
                            total_cpu += max(0.0, (ticks - prev_ticks) / dt * 100.0)
                            got_cpu = True
                    self._prev_ticks[pid] = (now, ticks)

                    status_txt = Path(f"/proc/{pid}/status").read_text(encoding="utf-8")
                    for line in status_txt.splitlines():
                        if line.startswith("VmRSS:"):
                            kb = float(line.split()[1])
                            total_rss_mb += kb / 1024.0
                            break
                except Exception:
                    continue
            if got_cpu or total_rss_mb > 0.0:
                self._samples[label].append((total_cpu, total_rss_mb))

    def summary(self) -> dict[str, dict[str, float]]:
        out: dict[str, dict[str, float]] = {}
        for label, rows in self._samples.items():
            if not rows:
                continue
            cpus = [r[0] for r in rows[1:]] if len(rows) > 1 else [r[0] for r in rows]
            mems = [r[1] for r in rows]
            out[label] = {
                "mean_cpu_pct": round(float(sum(cpus) / max(len(cpus), 1)), 2),
                "max_cpu_pct": round(float(max(cpus) if cpus else 0.0), 2),
                "mean_rss_mb": round(float(sum(mems) / len(mems)), 2),
                "max_rss_mb": round(float(max(mems)), 2),
            }
        return out


def _save_gas_map_png(msg: Any, out_path: Path) -> bool:
    try:
        from PIL import Image

        w, h = int(msg.info.width), int(msg.info.height)
        if w <= 0 or h <= 0:
            return False
        arr = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
        rgb = np.full((h, w, 3), 128, dtype=np.uint8)
        obs = arr >= 0
        vals = np.clip(arr, 0, 100)
        rgb[obs, 0] = np.clip(vals[obs] * 2.55, 0, 255).astype(np.uint8)
        rgb[obs, 1] = np.clip((100 - vals[obs]) * 2.2, 0, 255).astype(np.uint8)
        rgb[obs, 2] = 40
        Image.fromarray(np.flipud(rgb), mode="RGB").save(out_path)
        return True
    except Exception:
        return False


def main() -> int:
    parser = argparse.ArgumentParser(description="Autonomous frontier exploration benchmark runner.")
    parser.add_argument("--world-id", required=True, choices=("corridor_long", "zigzag", "loop", "mine_combined", "mine_combined_video"))
    parser.add_argument("--world-seed", type=int, default=1)
    parser.add_argument("--controller", default="rpp", choices=("rpp", "mppi"))
    parser.add_argument("--timeout-s", type=float, default=1200.0, help="Sim-time hard timeout (s).")
    parser.add_argument("--gas", action="store_true", help="Enable gas_sim_node.")
    parser.add_argument("--cliff-guard", dest="cliff_guard", action="store_true", default=True)
    parser.add_argument("--no-cliff-guard", dest="cliff_guard", action="store_false")
    parser.add_argument("--look", action="store_true", help="Enable  dark mine-look world and rover headlamp.")
    parser.add_argument("--look-open-top", action="store_true", help="Remove ceiling visual in look mode.")
    parser.add_argument("--video-cam", action="store_true", help="Enable optional chase camera sensor on /video_cam/image_raw.")
    parser.add_argument("--cad-visual", action="store_true", help="Use decimated merged CAD STL visual mesh.")
    parser.add_argument("--hw-profile", action="store_true", help="Run with hardware sensor/speed/latency limits, config/hw/*, and 4-core CPU pin.")
    parser.add_argument("--ekf-config", default="", help="Optional EKF yaml override (for before/after EKF comparison).")
    parser.add_argument("--hw-no-bias-cal", action="store_true", help="Disable 3s gyro bias calibration in hw_profile (for before-tuning EKF baseline).")
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--run-dir", default="")
    args = parser.parse_args()

    ts = time.strftime("%Y%m%d_%H%M%S", time.gmtime())
    run_dir = Path(args.run_dir).resolve() if args.run_dir else (WS_DIR / "runs" / f"explore_{args.world_id}_s{args.world_seed}_{ts}")
    run_dir.mkdir(parents=True, exist_ok=True)

    world_yaml = WS_DIR / "worlds" / f"{args.world_id}_s{args.world_seed}.world.yaml"
    if not world_yaml.is_file():
        subprocess.run(
            ["ros2", "run", "rover_worlds", "gen_world", "--id", args.world_id, "--seed", str(args.world_seed), "--out", str(WS_DIR / "worlds")],
            check=True,
       )
    world_spec = yaml.safe_load(world_yaml.read_text(encoding="utf-8"))
    start_xy = (float(world_spec["start"][0]), float(world_spec["start"][1]))
    start_yaw = float(world_spec["start"][2])

    cad_cfg = yaml.safe_load((WS_DIR / "config" / "cad_rover.yaml").read_text(encoding="utf-8"))
    chassis_l = float(cad_cfg["size"]["overall_length_m"])
    chassis_w = float(cad_cfg["size"]["overall_width_m"])
    half_l, half_w = chassis_l / 2.0, chassis_w / 2.0

    gt_yaml = WS_DIR / "worlds" / f"{args.world_id}_s{args.world_seed}_gt_map.yaml"
    gt = load_occupancy_map(gt_yaml)
    gt_dist_m = distance_transform_edt(~gt.occ) * gt.resolution
    h_px, w_px = gt.occ.shape

    pre_strays = find_stray_procs(ignore_substrings=("pgrep", "simctl.py", "explore_test.py"))
    if pre_strays:
        print(f"ABORT: foreign ROS/Gazebo processes already running ({len(pre_strays)}): {pre_strays[0]}", file=sys.stderr)
        return 3

    use_look = (args.look or args.look_open_top) and not args.hw_profile
    use_look_open = args.look_open_top and not args.hw_profile
    use_cad_vis = args.cad_visual and not args.hw_profile

    gas_csv = run_dir / "gas_sim.csv"
    launch_cmd = [
        "ros2", "launch", "rover_bringup", "full_nav.launch.py",
        f"world_id:={args.world_id}",
        f"world_seed:={args.world_seed}",
        f"controller:={args.controller}",
        f"gui:={'true' if args.gui else 'false'}",
        f"cliff_guard:={'true' if args.cliff_guard else 'false'}",
        f"gas:={'true' if args.gas else 'false'}",
        f"gas_csv_path:={gas_csv}",
        f"look:={'true' if use_look else 'false'}",
        f"look_open_top:={'true' if use_look_open else 'false'}",
        f"video_cam:={'true' if args.video_cam else 'false'}",
        f"cad_visual:={'true' if use_cad_vis else 'false'}",
        f"hw_profile:={'true' if args.hw_profile else 'false'}",
        f"hw_enable_bias_cal:={'false' if args.hw_no_bias_cal else 'true'}",
        "explore:=true",
        f"workspace_dir:={WS_DIR}",
    ]
    if args.ekf_config:
        launch_cmd.append(f"ekf_config:={args.ekf_config}")
    sim_log = run_dir / "sim.log"

    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()

    class ExploreMonitor(Node):
        def __init__(self) -> None:
            super().__init__("explore_test_monitor")
            self.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
            self.tf_buffer = Buffer(cache_time=Duration(seconds=20.0))
            self.tf_listener = TransformListener(self.tf_buffer, self)

            self.state = "starting"
            self.stats: dict[str, Any] = {}
            self.gt_pose: tuple[float, float, float, float] | None = None  # x, y, z, yaw
            self.ekf_pose: tuple[float, float, float] | None = None
            self.wheel_pose: tuple[float, float, float] | None = None
            self.ekf_pos_errs: list[float] = []
            self.ekf_yaw_errs: list[float] = []
            self.wheel_pos_errs: list[float] = []
            self.wheel_yaw_errs: list[float] = []
            self.cmd_v = 0.0
            self.cmd_w = 0.0
            self.gas_maps: dict[str, Any] = {}
            self.cam_non_black: bool | None = None
            self.cam_mean: float | None = None

            self.gt_samples: list[tuple[float, float, float, float, int, bool, float]] = []
            self.trace_rows: list[dict[str, Any]] = []
            self.plans: list[tuple[float, np.ndarray]] = []
            self.falls = 0
            self.touch_samples = 0
            self.min_clr_mm = 9999.0
            self.max_map_err_m = 0.0
            self.map_offset: tuple[float, float] | None = None

            state_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
            sensor_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
            self.create_subscription(String, "/exploration/state", self._on_state, state_qos)
            self.create_subscription(String, "/exploration/stats", self._on_stats, 10)
            self.create_subscription(PoseStamped, "/ground_truth/pose", self._on_gt, sensor_qos)
            self.create_subscription(Odometry, "/odometry/filtered", self._on_ekf, 30)
            self.create_subscription(Odometry, "/wheel/odom", self._on_wheel, 30)
            self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 20)
            self.create_subscription(NavPath, "/plan", self._on_plan, 10)
            self.create_subscription(Image, "/camera/image_raw", self._on_cam, sensor_qos)
            if args.gas:
                for sp in ("ch4", "co", "h2s", "o2"):
                    self.create_subscription(OccupancyGrid, f"/gas/map/{sp}", lambda m, s=sp: self._on_gas_map(s, m), 5)

        def now_s(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _on_state(self, msg: String) -> None:
            self.state = str(msg.data)

        def _on_stats(self, msg: String) -> None:
            try:
                self.stats = json.loads(msg.data)
            except Exception:
                pass

        def _on_gt(self, msg: PoseStamped) -> None:
            t = self.now_s()
            x = float(msg.pose.position.x)
            y = float(msg.pose.position.y)
            z = float(msg.pose.position.z)
            yaw = _quat_to_yaw(msg.pose.orientation)
            self.gt_pose = (x, y, z, yaw)
            if z < -0.15:
                self.falls += 1
            clr = _footprint_clearance_mm(x, y, yaw, half_l, half_w, gt_dist_m, gt.origin_x, gt.origin_y, gt.resolution, h_px, w_px)
            touch = clr < 20.0
            if touch:
                self.touch_samples += 1
            if clr < self.min_clr_mm:
                self.min_clr_mm = clr
            if t > 0.0:
                self.gt_samples.append((t, x, y, yaw, 1, touch, clr))

        def _on_ekf(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            self.ekf_pose = (float(p.x), float(p.y), _quat_to_yaw(msg.pose.pose.orientation))

        def _on_wheel(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            self.wheel_pose = (float(p.x), float(p.y), _quat_to_yaw(msg.pose.pose.orientation))

        def _on_cmd(self, msg: Twist) -> None:
            self.cmd_v = float(msg.linear.x)
            self.cmd_w = float(msg.angular.z)

        def _on_plan(self, msg: NavPath) -> None:
            t = self.now_s()
            if t > 0.0 and msg.poses:
                pts = np.array([[p.pose.position.x + start_xy[0], p.pose.position.y + start_xy[1]] for p in msg.poses], dtype=np.float32)
                self.plans.append((t, pts))

        def _on_cam(self, msg: Image) -> None:
            if self.cam_non_black is None and len(msg.data) > 0:
                arr = np.frombuffer(msg.data, dtype=np.uint8)
                self.cam_mean = float(np.mean(arr))
                self.cam_non_black = bool(np.max(arr) > 5 and self.cam_mean > 1.0)

        def _on_gas_map(self, species: str, msg: OccupancyGrid) -> None:
            self.gas_maps[species] = msg

        def sample_trace(self) -> None:
            t = self.now_s()
            if t <= 0.0 or self.gt_pose is None:
                return
            gx, gy, gz, gyaw = self.gt_pose
            # Convert GT pose from world frame to odom frame (anchored at start_xy, start_yaw)
            dx_w = gx - start_xy[0]
            dy_w = gy - start_xy[1]
            c0, s0 = math.cos(-start_yaw), math.sin(-start_yaw)
            gt_odom_x = dx_w * c0 - dy_w * s0
            gt_odom_y = dx_w * s0 + dy_w * c0
            gt_odom_yaw = _angle_diff(gyaw, start_yaw)
            if self.ekf_pose is not None:
                self.ekf_pos_errs.append(math.hypot(self.ekf_pose[0] - gt_odom_x, self.ekf_pose[1] - gt_odom_y))
                self.ekf_yaw_errs.append(abs(_angle_diff(self.ekf_pose[2], gt_odom_yaw)))
            if self.wheel_pose is not None:
                self.wheel_pos_errs.append(math.hypot(self.wheel_pose[0] - gt_odom_x, self.wheel_pose[1] - gt_odom_y))
                self.wheel_yaw_errs.append(abs(_angle_diff(self.wheel_pose[2], gt_odom_yaw)))
            mx, my, myaw = float("nan"), float("nan"), float("nan")
            map_err = float("nan")
            try:
                tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
                mx = float(tf.transform.translation.x)
                my = float(tf.transform.translation.y)
                myaw = _quat_to_yaw(tf.transform.rotation)
                if self.map_offset is None:
                    self.map_offset = (gx - mx, gy - my)
                map_err = math.hypot((mx + self.map_offset[0]) - gx, (my + self.map_offset[1]) - gy)
                if map_err > self.max_map_err_m:
                    self.max_map_err_m = map_err
            except TransformException:
                pass
            clr = _footprint_clearance_mm(gx, gy, gyaw, half_l, half_w, gt_dist_m, gt.origin_x, gt.origin_y, gt.resolution, h_px, w_px)
            self.trace_rows.append(
                {
                    "sim_t": round(t, 3),
                    "state": self.state,
                    "gt_x": round(gx, 4),
                    "gt_y": round(gy, 4),
                    "gt_z": round(gz, 4),
                    "gt_yaw": round(gyaw, 4),
                    "map_x": round(mx, 4) if math.isfinite(mx) else "",
                    "map_y": round(my, 4) if math.isfinite(my) else "",
                    "map_err_m": round(map_err, 4) if math.isfinite(map_err) else "",
                    "cmd_v": round(self.cmd_v, 3),
                    "cmd_w": round(self.cmd_w, 3),
                    "footprint_clr_mm": round(clr, 1),
                }
           )

    mon = ExploreMonitor()
    profiler = ProcCpuMemProfiler() if args.hw_profile else None
    t0_sim: float | None = None
    t0_wall = time.monotonic()
    last_trace_wall = 0.0
    last_prof_wall = 0.0
    gas_map_files: list[str] = []
    map_saved = False

    with managed_sim(launch_cmd, sim_log):
        # Wait for clock & GT pose
        deadline_boot = time.monotonic() + 45.0
        while time.monotonic() < deadline_boot:
            rclpy.spin_once(mon, timeout_sec=0.1)
            if mon.now_s() > 0.0 and mon.gt_pose is not None:
                t0_sim = mon.now_s()
                t0_wall = time.monotonic()
                break

        if t0_sim is not None:
            while True:
                rclpy.spin_once(mon, timeout_sec=0.05)
                now_w = time.monotonic()
                if now_w - last_trace_wall >= 0.1:
                    mon.sample_trace()
                    last_trace_wall = now_w
                if profiler is not None and (now_w - last_prof_wall >= 2.0):
                    profiler.sample()
                    last_prof_wall = now_w
                sim_elapsed = mon.now_s() - t0_sim
                if mon.state in ("done", "failed"):
                    break
                if sim_elapsed >= args.timeout_s:
                    mon.state = "timeout"
                    break

            # Save /map before tearing down sim
            save_proc = subprocess.run(
                ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(run_dir / "map"), "--ros-args", "-p", "use_sim_time:=true"],
                capture_output=True, text=True, timeout=20,
           )
            (run_dir / "map_saver.log").write_text(save_proc.stdout + "\n" + save_proc.stderr, encoding="utf-8")
            map_saved = (run_dir / "map.yaml").is_file() and (run_dir / "map.pgm").is_file()

            if args.gas:
                for sp, gm in mon.gas_maps.items():
                    out_p = run_dir / f"gas_map_{sp}.png"
                    if _save_gas_map_png(gm, out_p):
                        gas_map_files.append(out_p.name)
                if gas_csv.is_file():
                    gas_map_files.append(gas_csv.name)

    total_wall_s = max(time.monotonic() - t0_wall, 1e-3)
    total_sim_s = max((mon.now_s() - t0_sim) if t0_sim is not None else 0.0, 0.0)
    rtf = total_sim_s / total_wall_s

    # Write trace CSV
    if mon.trace_rows:
        with (run_dir / "trace_10hz.csv").open("w", newline="", encoding="utf-8") as fh:
            w_csv = csv.DictWriter(fh, fieldnames=list(mon.trace_rows[0].keys()))
            w_csv.writeheader()
            w_csv.writerows(mon.trace_rows)

    # Path length & return-home GT error
    path_len = 0.0
    for i in range(1, len(mon.gt_samples)):
        path_len += math.hypot(mon.gt_samples[i][1] - mon.gt_samples[i - 1][1], mon.gt_samples[i][2] - mon.gt_samples[i - 1][2])
    end_xy = (mon.gt_pose[0], mon.gt_pose[1]) if mon.gt_pose else start_xy
    return_home_gt_err_m = math.hypot(end_xy[0] - start_xy[0], end_xy[1] - start_xy[1])

    # Count recoveries from sim.log
    sim_txt = sim_log.read_text(encoding="utf-8", errors="ignore") if sim_log.is_file() else ""
    recoveries = len(re.findall(r"(Running spin|Running backup|Running wait|Executing spin|Executing backup)", sim_txt, re.IGNORECASE))

    # Write replay.npz & render replay.mp4
    replay_path = ""
    if mon.gt_samples:
        gt_arr = mon.gt_samples
        tr_t = np.array([r["sim_t"] for r in mon.trace_rows], dtype=np.float64) if mon.trace_rows else np.array([gt_arr[0][0]])
        tr_v = np.array([r["cmd_v"] for r in mon.trace_rows], dtype=np.float32) if mon.trace_rows else np.array([0.0], dtype=np.float32)
        tr_w = np.array([r["cmd_w"] for r in mon.trace_rows], dtype=np.float32) if mon.trace_rows else np.array([0.0], dtype=np.float32)
        tr_rec = np.zeros_like(tr_t, dtype=np.int32)
        plans_t = np.array([p[0] for p in mon.plans], dtype=np.float64)
        offsets = [0]
        all_pts = []
        for _pt, arr in mon.plans:
            all_pts.append(arr)
            offsets.append(offsets[-1] + len(arr))
        plans_xy = np.vstack(all_pts) if all_pts else np.zeros((0, 2), dtype=np.float32)
        np.savez_compressed(
            run_dir / "replay.npz",
            world_id=np.array(args.world_id),
            world_seed=np.array(args.world_seed),
            controller=np.array(f"{args.controller}+explore"),
            chassis_l=np.array(chassis_l),
            chassis_w=np.array(chassis_w),
            gt_t=np.array([g[0] for g in gt_arr], dtype=np.float64),
            gt_x=np.array([g[1] for g in gt_arr], dtype=np.float32),
            gt_y=np.array([g[2] for g in gt_arr], dtype=np.float32),
            gt_yaw=np.array([g[3] for g in gt_arr], dtype=np.float32),
            gt_goal_idx=np.array([g[4] for g in gt_arr], dtype=np.int32),
            gt_touch=np.array([g[5] for g in gt_arr], dtype=bool),
            gt_clr_mm=np.array([g[6] for g in gt_arr], dtype=np.float32),
            trace_t=tr_t,
            trace_v=tr_v,
            trace_w=tr_w,
            trace_recov=tr_rec,
            goals_world=np.array([[start_xy[0], start_xy[1], start_yaw]], dtype=np.float32),
            plans_t=plans_t,
            plans_offsets=np.array(offsets, dtype=np.int32),
            plans_xy=plans_xy,
       )
        try:
            replay_path = str(render_replay(run_dir))
        except Exception as exc:
            replay_path = f"ERROR:{exc}"

    # Write manifest & score map + coverage
    write_manifest(run_dir / "manifest.json", WS_DIR, world_id=args.world_id, world_seed=args.world_seed, fov_mode="360", extra={"mode": "explore", "controller": args.controller, "gas": args.gas})
    scores: dict[str, Any] = {}
    coverage = 0.0
    if map_saved:
        try:
            scores = score_run(run_dir, WS_DIR / "worlds")
            bp = scores.get("secondary_offset", {})
            best_pose = (float(bp.get("dx_m", 0.0)), float(bp.get("dy_m", 0.0)), math.radians(float(bp.get("dyaw_deg", 0.0))))
            coverage = _compute_reachable_coverage(gt_yaml, run_dir / "map.yaml", world_spec, start_xy, start_yaw, best_pose)
        except Exception as exc:
            scores = {"error": str(exc)}

    mon.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    strays = len(find_stray_procs(ignore_substrings=("pgrep", "simctl.py", "explore_test.py")))

    result = {
        "world_id": args.world_id,
        "world_seed": args.world_seed,
        "controller": args.controller,
        "final_state": mon.state,
        "done_reason": str(mon.stats.get("done_reason", "")),
        "coverage": round(coverage, 4),
        "map_occ_iou_primary": round(float(scores.get("primary", {}).get("occ_iou", 0.0)), 4),
        "map_occ_iou_secondary": round(float(scores.get("secondary", {}).get("occ_iou", 0.0)), 4),
        "map_free_iou_primary": round(float(scores.get("primary", {}).get("free_iou", 0.0)), 4),
        "path_length_m": round(path_len, 2),
        "total_sim_s": round(total_sim_s, 2),
        "total_wall_s": round(total_wall_s, 2),
        "rtf": round(rtf, 3),
        "recoveries": recoveries,
        "touch_samples": mon.touch_samples,
        "min_footprint_clearance_mm": round(mon.min_clr_mm, 1),
        "falls": mon.falls,
        "return_home_gt_err_m": round(return_home_gt_err_m, 3),
        "goals_attempted": int(mon.stats.get("goals_attempted", 0)),
        "goals_succeeded": int(mon.stats.get("goals_succeeded", 0)),
        "goals_failed": int(mon.stats.get("goals_failed", 0)),
        "goals_blacklisted": int(mon.stats.get("blacklisted_count", 0)),
        "failed_goals": mon.stats.get("failed_goals", []),
        "max_map_pose_err_m": round(mon.max_map_err_m, 3),
        "hw_profile": bool(args.hw_profile),
        "ekf_vs_gt": {
            "pos_rmse_m": round(math.sqrt(sum(e * e for e in mon.ekf_pos_errs) / max(len(mon.ekf_pos_errs), 1)), 4),
            "pos_final_m": round(mon.ekf_pos_errs[-1], 4) if mon.ekf_pos_errs else None,
            "yaw_rmse_deg": round(
                math.degrees(math.sqrt(sum(e * e for e in mon.ekf_yaw_errs) / max(len(mon.ekf_yaw_errs), 1))), 3
            ),
            "yaw_max_deg": round(math.degrees(max(mon.ekf_yaw_errs)), 3) if mon.ekf_yaw_errs else None,
        },
        "wheel_odom_vs_gt": {
            "pos_rmse_m": round(math.sqrt(sum(e * e for e in mon.wheel_pos_errs) / max(len(mon.wheel_pos_errs), 1)), 4),
            "pos_final_m": round(mon.wheel_pos_errs[-1], 4) if mon.wheel_pos_errs else None,
            "yaw_rmse_deg": round(
                math.degrees(math.sqrt(sum(e * e for e in mon.wheel_yaw_errs) / max(len(mon.wheel_yaw_errs), 1))), 3
            ),
            "yaw_max_deg": round(math.degrees(max(mon.wheel_yaw_errs)), 3) if mon.wheel_yaw_errs else None,
        },
        "cpu_mem_stats": profiler.summary() if profiler is not None else {},
        "camera_non_black": mon.cam_non_black,
        "camera_mean_luma": round(mon.cam_mean, 2) if mon.cam_mean is not None else None,
        "gas_map_files": gas_map_files,
        "replay_path": replay_path,
        "stray_processes": strays,
    }
    (run_dir / "explore_result.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    summary = (
        f"EXPLORE_RUN world={args.world_id}_s{args.world_seed} state={mon.state} "
        f"cov={coverage*100:.1f}% iou={result['map_occ_iou_primary']:.3f} "
        f"path={path_len:.1f}m t={total_sim_s:.1f}s rtf={rtf:.3f} "
        f"recov={recoveries} touch={mon.touch_samples} falls={mon.falls} "
        f"home_err={return_home_gt_err_m:.3f}m goals={result['goals_attempted']} bl={result['goals_blacklisted']} "
        f"max_map_err={mon.max_map_err_m:.3f}m cam_ok={mon.cam_non_black} stray={strays} run_dir={run_dir}"
   )
    (run_dir / "summary.txt").write_text(summary + "\n", encoding="utf-8")
    print(summary)
    return 0 if (mon.state == "done" and mon.falls == 0 and mon.touch_samples == 0) else 1


if __name__ == "__main__":
    sys.exit(main())
