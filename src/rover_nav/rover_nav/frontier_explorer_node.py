"""Autonomous frontier exploration + return-home ROS 2 node (no ground truth).

Subscribes only to /map (OccupancyGrid) and TF (map -> base_link).
Uses Nav2 NavigateToPose (and optional ComputePathToPose for path-distance scoring).
Publishes /exploration/state (std_msgs/String: exploring|returning|done|failed),
/exploration/markers (visualization_msgs/MarkerArray: frontier centroids green,
current goal yellow, blacklisted red, home blue), and /exploration/path
(nav_msgs/Path: rover trace from map->base_link TF).
"""

import json
import math
from pathlib import Path
from typing import Any

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path as NavPath
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from rover_nav.frontier_logic import (
    BlacklistEntry,
    FrontierCluster,
    find_frontier_clusters,
    has_unknown_near,
    record_failure,
    select_best_frontier,
)


def _quat_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class FrontierExplorerNode(Node):
    """Thin ROS 2 wrapper around frontier_logic for autonomous exploration and return-home."""

    def __init__(self) -> None:
        super().__init__("frontier_explorer")
        self.declare_parameter("config_file", "")
        cfg_arg = self.get_parameter("config_file").get_parameter_value().string_value.strip()
        cfg = self._load_config(cfg_arg)["frontier_explorer"]

        self._map_frame: str = str(cfg["map_frame"])
        self._base_frame: str = str(cfg["base_frame"])
        self._free_thresh: int = int(cfg["free_thresh"])
        self._occ_thresh: int = int(cfg["occupied_thresh"])
        self._min_cluster_size: int = int(cfg["min_cluster_size"])
        self._min_goal_clr: float = float(cfg["min_goal_clearance_m"])
        self._goal_search_r: float = float(cfg["goal_search_radius_m"])
        self._min_goal_dist: float = float(cfg["min_goal_dist_m"])
        self._dist_w: float = float(cfg["distance_weight"])
        self._size_w: float = float(cfg["size_weight"])
        self._use_path_score: bool = bool(cfg["use_compute_path_scoring"])
        self._top_k: int = int(cfg["top_k_path_candidates"])
        self._path_timeout_s: float = float(cfg["compute_path_timeout_s"])
        self._goal_advance_dist: float = float(cfg["goal_advance_dist_m"])
        self._goal_timeout_s: float = float(cfg["goal_timeout_s"])
        self._progress_timeout_s: float = float(cfg["progress_timeout_s"])
        self._progress_min_dist: float = float(cfg["progress_min_dist_m"])
        self._bl_radius: float = float(cfg["blacklist_radius_m"])
        self._max_failures: int = int(cfg["max_goal_failures"])
        self._no_frontier_checks: int = int(cfg["no_frontier_checks"])
        self._time_budget_s: float = float(cfg["time_budget_s"])
        self._return_timeout_s: float = float(cfg["return_home_timeout_s"])
        self._return_retries: int = int(cfg["return_home_retries"])
        self._home_tol: float = float(cfg["home_xy_tolerance_m"])
        self._trace_min_step_m: float = float(cfg.get("trace_min_step_m", 0.10))

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
       )
        state_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
       )
        self._pub_state = self.create_publisher(String, str(cfg["state_topic"]), state_qos)
        self._pub_stats = self.create_publisher(String, "/exploration/stats", 10)
        self._pub_markers = self.create_publisher(MarkerArray, str(cfg["markers_topic"]), 10)
        self._pub_path = self.create_publisher(NavPath, str(cfg.get("path_topic", "/exploration/path")), 10)
        self.create_subscription(OccupancyGrid, str(cfg["map_topic"]), self._on_map, map_qos)

        self._nav_client = ActionClient(self, NavigateToPose, str(cfg["nav_action"]))
        self._path_client = ActionClient(self, ComputePathToPose, str(cfg["compute_path_action"]))

        # Runtime state
        self._grid: np.ndarray | None = None
        self._map_origin: tuple[float, float] = (0.0, 0.0)
        self._map_res: float = 0.05
        self._home_pose: tuple[float, float, float] | None = None
        self._start_sim_t: float | None = None
        self._state: str = "exploring"
        self._done_reason: str = ""
        self._blacklist: list[BlacklistEntry] = []
        self._last_clusters: list[FrontierCluster] = []
        self._trace_path = NavPath()
        self._trace_path.header.frame_id = self._map_frame
        self._last_trace_xy: tuple[float, float] | None = None
        self._empty_checks: int = 0
        self._goals_attempted: int = 0
        self._goals_succeeded: int = 0
        self._goals_failed: int = 0
        self._failed_goals: list[dict[str, Any]] = []

        # Active Nav2 goal tracking
        self._goal_handle: Any = None
        self._goal_send_future: Any = None
        self._goal_result_future: Any = None
        self._active_goal_xy: tuple[float, float] | None = None
        self._active_goal_start_t: float = 0.0
        self._last_progress_t: float = 0.0
        self._last_progress_xy: tuple[float, float] | None = None
        self._return_attempt: int = 0

        # Async ComputePathToPose batch state
        self._pending_clusters: list[FrontierCluster] = []
        self._path_futures: list[tuple[int, Any, float]] = []
        self._path_dists: dict[int, float | None] = {}

        self._publish_state("exploring")
        rate_hz = max(0.2, float(cfg["loop_rate_hz"]))
        self.create_timer(1.0 / rate_hz, self._tick)

    @staticmethod
    def _load_config(cfg_arg: str) -> dict:
        if cfg_arg:
            p = Path(cfg_arg)
            if p.is_file():
                return yaml.safe_load(p.read_text(encoding="utf-8"))
        for cand in [
            Path.cwd() / "config" / "explore.yaml",
            *(par / "config" / "explore.yaml" for par in Path(__file__).resolve().parents),
        ]:
            if cand.is_file():
                return yaml.safe_load(cand.read_text(encoding="utf-8"))
        raise FileNotFoundError("Could not locate config/explore.yaml; pass config_file parameter.")

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_state(self, state: str) -> None:
        if state != self._state:
            self.get_logger().info(f"Exploration state: {self._state} -> {state}")
        self._state = state
        self._pub_state.publish(String(data=state))
        self._publish_stats()

    def _publish_stats(self) -> None:
        bl_count = sum(1 for b in self._blacklist if b.failures >= self._max_failures)
        payload = {
            "state": self._state,
            "done_reason": self._done_reason,
            "goals_attempted": self._goals_attempted,
            "goals_succeeded": self._goals_succeeded,
            "goals_failed": self._goals_failed,
            "blacklisted_count": bl_count,
            "failed_goals": self._failed_goals[-20:],
        }
        self._pub_stats.publish(String(data=json.dumps(payload)))

    def _on_map(self, msg: OccupancyGrid) -> None:
        w = int(msg.info.width)
        h = int(msg.info.height)
        if w <= 0 or h <= 0 or len(msg.data) != w * h:
            return
        self._grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        self._map_origin = (float(msg.info.origin.position.x), float(msg.info.origin.position.y))
        self._map_res = float(msg.info.resolution)

    def _lookup_robot_pose(self) -> tuple[float, float, float] | None:
        try:
            tf = self._tf_buffer.lookup_transform(self._map_frame, self._base_frame, rclpy.time.Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            return (float(t.x), float(t.y), _yaw_from_quat(float(q.x), float(q.y), float(q.z), float(q.w)))
        except Exception:
            return None

    def _make_pose_stamped(self, x: float, y: float, yaw: float) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = self._map_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        qx, qy, qz, qw = _quat_from_yaw(yaw)
        ps.pose.orientation.x = qx
        ps.pose.orientation.y = qy
        ps.pose.orientation.z = qz
        ps.pose.orientation.w = qw
        return ps

    def _cancel_active_goal(self) -> None:
        if self._goal_handle is not None:
            try:
                self._goal_handle.cancel_goal_async()
            except Exception:
                pass
        self._goal_handle = None
        self._goal_send_future = None
        self._goal_result_future = None
        self._active_goal_xy = None

    def _send_nav_goal(self, x: float, y: float, yaw: float, now_s: float, robot_xy: tuple[float, float]) -> None:
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self._make_pose_stamped(x, y, yaw)
        self._goal_send_future = self._nav_client.send_goal_async(goal_msg)
        self._goal_handle = None
        self._goal_result_future = None
        self._active_goal_xy = (x, y)
        self._active_goal_start_t = now_s
        self._last_progress_t = now_s
        self._last_progress_xy = robot_xy
        self._goals_attempted += 1
        self.get_logger().info(
            f"Sending goal #{self._goals_attempted} ({self._state}): ({x:.2f}, {y:.2f})"
       )

    def _update_and_publish_trace(self, pose: tuple[float, float, float]) -> None:
        rx, ry, ryaw = pose
        if self._last_trace_xy is None or math.hypot(rx - self._last_trace_xy[0], ry - self._last_trace_xy[1]) >= self._trace_min_step_m:
            self._trace_path.poses.append(self._make_pose_stamped(rx, ry, ryaw))
            self._last_trace_xy = (rx, ry)
        self._trace_path.header.frame_id = self._map_frame
        self._trace_path.header.stamp = self.get_clock().now().to_msg()
        self._pub_path.publish(self._trace_path)

    def _publish_markers(self, clusters: list[FrontierCluster], chosen: FrontierCluster | None) -> None:
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        del_m = Marker()
        del_m.header.frame_id = self._map_frame
        del_m.header.stamp = stamp
        del_m.action = Marker.DELETEALL
        ma.markers.append(del_m)

        # Frontier centroids (green)
        for idx, cl in enumerate(clusters):
            m = Marker()
            m.header.frame_id = self._map_frame
            m.header.stamp = stamp
            m.ns = "frontier_centroids"
            m.id = idx + 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = cl.centroid_xy[0]
            m.pose.position.y = cl.centroid_xy[1]
            m.pose.position.z = 0.15
            m.pose.orientation.w = 1.0
            m.scale.x = 0.20
            m.scale.y = 0.20
            m.scale.z = 0.20
            m.color.r = 0.1
            m.color.g = 0.9
            m.color.b = 0.2
            m.color.a = 0.85
            ma.markers.append(m)

        # Current goal (yellow)
        goal_xy = chosen.goal_xy if chosen is not None else self._active_goal_xy
        if goal_xy is not None:
            gm = Marker()
            gm.header.frame_id = self._map_frame
            gm.header.stamp = stamp
            gm.ns = "current_goal"
            gm.id = 1
            gm.type = Marker.SPHERE
            gm.action = Marker.ADD
            gm.pose.position.x = goal_xy[0]
            gm.pose.position.y = goal_xy[1]
            gm.pose.position.z = 0.22
            gm.pose.orientation.w = 1.0
            gm.scale.x = 0.32
            gm.scale.y = 0.32
            gm.scale.z = 0.32
            gm.color.r = 1.0
            gm.color.g = 0.9
            gm.color.b = 0.0
            gm.color.a = 0.95
            ma.markers.append(gm)

        # Blacklisted goals (red)
        bl_id = 1
        for entry in self._blacklist:
            if entry.failures < self._max_failures:
                continue
            bm = Marker()
            bm.header.frame_id = self._map_frame
            bm.header.stamp = stamp
            bm.ns = "blacklisted"
            bm.id = bl_id
            bl_id += 1
            bm.type = Marker.CUBE
            bm.action = Marker.ADD
            bm.pose.position.x = entry.x
            bm.pose.position.y = entry.y
            bm.pose.position.z = 0.18
            bm.pose.orientation.w = 1.0
            bm.scale.x = 0.26
            bm.scale.y = 0.26
            bm.scale.z = 0.26
            bm.color.r = 0.95
            bm.color.g = 0.15
            bm.color.b = 0.15
            bm.color.a = 0.90
            ma.markers.append(bm)

        # Home pose (blue)
        if self._home_pose is not None:
            hm = Marker()
            hm.header.frame_id = self._map_frame
            hm.header.stamp = stamp
            hm.ns = "home"
            hm.id = 1
            hm.type = Marker.CYLINDER
            hm.action = Marker.ADD
            hm.pose.position.x = self._home_pose[0]
            hm.pose.position.y = self._home_pose[1]
            hm.pose.position.z = 0.18
            hm.pose.orientation.w = 1.0
            hm.scale.x = 0.32
            hm.scale.y = 0.32
            hm.scale.z = 0.36
            hm.color.r = 0.15
            hm.color.g = 0.45
            hm.color.b = 1.0
            hm.color.a = 0.95
            ma.markers.append(hm)

        self._pub_markers.publish(ma)

    def _poll_active_goal(self, now_s: float, robot_xy: tuple[float, float], timeout_s: float) -> str:
        """Return 'active', 'succeeded', 'failed', or 'idle'."""
        if self._goal_send_future is not None:
            if not self._goal_send_future.done():
                return "active"
            gh = self._goal_send_future.result()
            self._goal_send_future = None
            if gh is None or not gh.accepted:
                self._active_goal_xy = None
                return "failed"
            self._goal_handle = gh
            self._goal_result_future = gh.get_result_async()
            return "active"

        if self._goal_result_future is not None:
            if self._goal_result_future.done():
                res = self._goal_result_future.result()
                status = res.status if res is not None else GoalStatus.STATUS_ABORTED
                self._goal_handle = None
                self._goal_result_future = None
                return "succeeded" if status == GoalStatus.STATUS_SUCCEEDED else "failed"

            # Track robot progress while navigating
            if self._last_progress_xy is None:
                self._last_progress_xy = robot_xy
                self._last_progress_t = now_s
            elif math.hypot(robot_xy[0] - self._last_progress_xy[0], robot_xy[1] - self._last_progress_xy[1]) >= self._progress_min_dist:
                self._last_progress_xy = robot_xy
                self._last_progress_t = now_s

            if (now_s - self._active_goal_start_t) > timeout_s:
                self.get_logger().warn(f"Goal timed out after {timeout_s:.1f}s; canceling.")
                self._cancel_active_goal()
                return "failed"

            if (now_s - self._last_progress_t) > self._progress_timeout_s:
                self.get_logger().warn(f"No progress for {self._progress_timeout_s:.1f}s; canceling.")
                self._cancel_active_goal()
                return "failed"

            return "active"

        return "idle"

    def _start_return_home(self, now_s: float, robot_xy: tuple[float, float]) -> None:
        self._cancel_active_goal()
        self._publish_state("returning")
        if self._home_pose is None:
            self._publish_state("failed")
            return
        hx, hy, hyaw = self._home_pose
        if math.hypot(robot_xy[0] - hx, robot_xy[1] - hy) <= self._home_tol:
            self._publish_state("done")
            return
        self._return_attempt += 1
        self._send_nav_goal(hx, hy, hyaw, now_s, robot_xy)

    def _tick(self) -> None:
        pose = self._lookup_robot_pose()
        if pose is not None:
            self._update_and_publish_trace(pose)

        if self._state in ("done", "failed"):
            self._pub_state.publish(String(data=self._state))
            self._publish_markers([], None)
            return

        if pose is None or self._grid is None:
            return
        rx, ry, _ = pose
        now_s = self._now_s()
        if now_s <= 0.0:
            return

        if self._home_pose is None:
            self._home_pose = pose
            self._start_sim_t = now_s
            self.get_logger().info(f"Stored home pose in {self._map_frame}: ({rx:.3f}, {ry:.3f}, yaw={pose[2]:.3f})")

        if not self._nav_client.server_is_ready():
            return

        # Re-publish current state so late subscribers see it
        self._pub_state.publish(String(data=self._state))
        self._publish_stats()

        if self._state == "returning":
            status = self._poll_active_goal(now_s, (rx, ry), self._return_timeout_s)
            self._publish_markers([], None)
            hx, hy, hyaw = self._home_pose
            dist_home = math.hypot(rx - hx, ry - hy)
            if dist_home <= self._home_tol:
                self._cancel_active_goal()
                self._publish_state("done")
                return
            if status in ("succeeded", "failed", "idle"):
                if status == "succeeded":
                    self.get_logger().warn(
                        f"Return-home goal returned succeeded at dist={dist_home:.2f}m > {self._home_tol:.2f}m; re-sending home goal."
                   )
                if self._return_attempt < self._return_retries:
                    self._return_attempt += 1
                    self._send_nav_goal(hx, hy, hyaw, now_s, (rx, ry))
                else:
                    self._done_reason = "return_home_failed"
                    self._publish_state("failed")
            return

        # State == "exploring"
        if self._start_sim_t is not None and (now_s - self._start_sim_t) >= self._time_budget_s:
            self._done_reason = "time_budget_reached"
            self.get_logger().info("Exploration time budget reached; returning home.")
            self._start_return_home(now_s, (rx, ry))
            return

        # Poll active navigation goal (capture goal_xy before poll so timeouts/rejections still blacklist)
        active_xy = self._active_goal_xy
        status = self._poll_active_goal(now_s, (rx, ry), self._goal_timeout_s)
        if status == "failed" and active_xy is not None:
            self._goals_failed += 1
            cnt = record_failure(active_xy[0], active_xy[1], self._blacklist, self._bl_radius)
            self._failed_goals.append({"xy": [round(active_xy[0], 3), round(active_xy[1], 3)], "failures": cnt})
            self.get_logger().warn(
                f"Frontier goal ({active_xy[0]:.2f}, {active_xy[1]:.2f}) failed ({cnt}/{self._max_failures})."
           )
            self._active_goal_xy = None
        elif status == "succeeded":
            self._goals_succeeded += 1
            self._active_goal_xy = None
        elif status == "active" and self._active_goal_xy is not None:
            # Advance smoothly once within goal_advance_dist: let Nav2 preempt on next send_goal_async
            # instead of calling cancel_goal_async() right before sending (which races and aborts the new goal).
            gx, gy = self._active_goal_xy
            dist_to_goal = math.hypot(rx - gx, ry - gy)
            if dist_to_goal <= self._goal_advance_dist:
                self._goal_handle = None
                self._goal_send_future = None
                self._goal_result_future = None
                self._active_goal_xy = None
            else:
                self._publish_markers(self._last_clusters, None)
                return

        # Find frontiers on latest /map
        clusters = find_frontier_clusters(
            self._grid,
            self._map_origin[0],
            self._map_origin[1],
            self._map_res,
            (rx, ry),
            free_thresh=self._free_thresh,
            occupied_thresh=self._occ_thresh,
            min_cluster_size=self._min_cluster_size,
            min_goal_clearance_m=self._min_goal_clr,
            goal_search_radius_m=self._goal_search_r,
            min_goal_dist_m=self._min_goal_dist,
            blacklist=self._blacklist,
            blacklist_radius_m=self._bl_radius,
            max_goal_failures=self._max_failures,
       )
        self._last_clusters = clusters

        if not clusters:
            self._empty_checks += 1
            self._publish_markers([], None)
            self.get_logger().info(f"No valid frontiers ({self._empty_checks}/{self._no_frontier_checks}).")
            if self._empty_checks >= self._no_frontier_checks:
                self._done_reason = f"no_valid_frontiers_{self._no_frontier_checks}x"
                self.get_logger().info("Exploration complete; returning home.")
                self._start_return_home(now_s, (rx, ry))
            return

        self._empty_checks = 0
        # Sort by Euclidean score first, optionally refine top-K via ComputePathToPose
        clusters.sort(key=lambda c: self._dist_w * c.euclid_dist_m - self._size_w * (c.size_cells * self._map_res))
        chosen = select_best_frontier(
            clusters,
            self._map_res,
            distance_weight=self._dist_w,
            size_weight=self._size_w,
       )
        if chosen is None:
            return

        gx, gy = chosen.goal_xy
        yaw = math.atan2(gy - ry, gx - rx)
        self._send_nav_goal(gx, gy, yaw, now_s, (rx, ry))
        self._publish_markers(clusters, chosen)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
