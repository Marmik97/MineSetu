"""SIM-ONLY ROS 2 gas simulation node.

WARNING: This node is SIMULATION-ONLY. It subscribes to /ground_truth/pose
strictly to sample the analytic gas field at the true 3D poses of
gas_cluster_link and temp_link. Ground-truth pose is NEVER published.

Per-gas OccupancyGrid hazard maps are placed using the map -> base_link TF
(SLAM/EKF pose, NOT ground truth) so the mapping pipeline matches hardware.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any, Callable

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Temperature
from std_msgs.msg import Float32, String
import tf2_ros

from rover_gas.alarms import AlarmEvaluator, load_gas_config
from rover_gas.field import GasField
from rover_gas.sensors import SensorSuite

SIM_ONLY = True

CSV_COLUMNS = [
    "time_s",
    "x_est",
    "y_est",
    "x_true",
    "y_true",
    "z_gas_true",
    "z_temp_true",
    "ch4_true_ppm",
    "co_true_ppm",
    "h2s_true_ppm",
    "o2_true_pct",
    "temp_true_c",
    "mq4_raw_v",
    "mq7_raw_v",
    "mq136_raw_v",
    "ao03_raw_ma",
    "mcp9808_raw_c",
    "ch4_est_ppm",
    "co_est_ppm",
    "h2s_est_ppm",
    "o2_est_pct",
    "temp_est_c",
    "mq4_valid",
    "mq7_valid",
    "mq136_valid",
    "ao03_valid",
    "mcp9808_valid",
    "ch4_flag_level",
    "co_flag_level",
    "h2s_flag_level",
    "o2_flag_level",
    "ch4_flag_label",
    "co_flag_label",
    "h2s_flag_label",
    "o2_flag_label",
    "ch4_true_level",
    "co_true_level",
    "h2s_true_level",
    "o2_true_level",
    "profile",
]


def _rotate_vec_by_quat(vx: float, vy: float, vz: float, qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    """Rotate 3D vector (vx, vy, vz) by unit quaternion (qx, qy, qz, qw)."""
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    rx = vx + qw * tx + (qy * tz - qz * ty)
    ry = vy + qw * ty + (qz * tx - qx * tz)
    rz = vz + qw * tz + (qx * ty - qy * tx)
    return rx, ry, rz


class SeverityGrid:
    """2D max-severity OccupancyGrid accumulator (0.25 m cells, -1 unknown, 0..100 severity)."""

    def __init__(self, resolution_m: float, width_m: float, height_m: float, origin_x_m: float, origin_y_m: float) -> None:
        self.resolution_m = float(resolution_m)
        self.width = int(round(width_m / self.resolution_m))
        self.height = int(round(height_m / self.resolution_m))
        self.origin_x_m = float(origin_x_m)
        self.origin_y_m = float(origin_y_m)
        self.data = np.full((self.height, self.width), -1, dtype=np.int8)

    def update(self, x_m: float, y_m: float, severity_0_100: int) -> bool:
        """Update cell at (x_m, y_m) with max severity. Returns True if in bounds."""
        if severity_0_100 < 0:
            return False
        gx = int(math.floor((x_m - self.origin_x_m) / self.resolution_m))
        gy = int(math.floor((y_m - self.origin_y_m) / self.resolution_m))
        if gx < 0 or gx >= self.width or gy < 0 or gy >= self.height:
            return False
        val = int(min(max(severity_0_100, 0), 100))
        cur = int(self.data[gy, gx])
        if cur < 0 or val > cur:
            self.data[gy, gx] = np.int8(val)
        return True

    def to_msg(self, stamp, frame_id: str) -> OccupancyGrid:
        """Build nav_msgs/OccupancyGrid message."""
        msg = OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.info.resolution = self.resolution_m
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = self.origin_x_m
        msg.info.origin.position.y = self.origin_y_m
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0
        msg.data = self.data.ravel(order="C").tolist()
        return msg


class GasSimNode(Node):
    """SIM-ONLY ROS 2 node sampling the analytic gas field and publishing sensor outputs, flags, and maps."""

    def __init__(
        self,
        config_path: str | None = None,
        tf_lookup_fn: Callable[[str, str], TransformStamped | None] | None = None,
   ) -> None:
        super().__init__("gas_sim_node")

        self.declare_parameter("config_path", config_path or "config/gas.yaml")
        self.declare_parameter("world_id", "default")
        self.declare_parameter("seed", 0)
        self.declare_parameter("alarm_profile", "")
        self.declare_parameter("prewarmed", False)
        self.declare_parameter("csv_log_path", "")
        self.declare_parameter("sim_only", True)

        cfg_path = str(self.get_parameter("config_path").value)
        self.cfg = load_gas_config(cfg_path)
        ncfg = self.cfg["node"]

        world_id = str(self.get_parameter("world_id").value)
        seed = int(self.get_parameter("seed").value)
        profile_param = str(self.get_parameter("alarm_profile").value)
        profile = profile_param if profile_param else str(self.cfg["alarms"]["default_profile"])
        prewarmed = bool(self.get_parameter("prewarmed").value)
        csv_param = str(self.get_parameter("csv_log_path").value)
        csv_path = csv_param if csv_param else str(ncfg["csv_log_path"])

        self.sim_only = bool(self.get_parameter("sim_only").value)
        if not self.sim_only:
            self.get_logger().error("gas_sim_node is SIM-ONLY and must not run with sim_only:=false")
            raise RuntimeError("gas_sim_node is simulation-only")

        self.get_logger().warn(
            f"[SIM-ONLY] gas_sim_node started (world={world_id}, seed={seed}, profile={profile}, prewarmed={prewarmed}). "
            "Uses /ground_truth/pose ONLY for field sampling; OccupancyGrid maps use map->base_link TF."
       )

        self.field = GasField(self.cfg, world_id=world_id, seed=seed)
        self.sensors = SensorSuite(self.cfg, seed=seed, prewarmed=prewarmed)
        self.evaluator = AlarmEvaluator(self.cfg, profile=profile)

        self.map_frame = str(ncfg["map_frame"])
        self.base_frame = str(ncfg["base_frame"])
        self.gas_cluster_frame = str(ncfg["gas_cluster_frame"])
        self.temp_frame = str(ncfg["temp_frame"])

        self._tf_lookup_override = tf_lookup_fn
        self._tf_buffer = tf2_ros.Buffer() if tf_lookup_fn is None else None
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self) if self._tf_buffer is not None else None

        self._latest_gt_pose: PoseStamped | None = None
        self._last_sample_t_s: float | None = None
        self._start_t_s: float | None = None
        self._temp_noise_var = float(self.cfg["sensors"]["mcp9808"]["noise_c_std"]) ** 2

        topics = ncfg["topics"]
        self._gt_sub = self.create_subscription(
            PoseStamped, str(ncfg["gt_pose_topic"]), self._on_gt_pose, qos_profile_sensor_data
       )
        self._pub_mq4 = self.create_publisher(Float32, str(topics["mq4_raw"]), 10)
        self._pub_mq7 = self.create_publisher(Float32, str(topics["mq7_raw"]), 10)
        self._pub_mq136 = self.create_publisher(Float32, str(topics["mq136_raw"]), 10)
        self._pub_ao03 = self.create_publisher(Float32, str(topics["ao03_raw"]), 10)
        self._pub_temp = self.create_publisher(Temperature, str(topics["temp"]), 10)
        self._pub_flags = self.create_publisher(String, str(topics["flags"]), 10)

        self._grids: dict[str, SeverityGrid] = {}
        self._map_pubs: dict[str, Any] = {}
        for gas in ("ch4", "co", "h2s", "o2"):
            self._grids[gas] = SeverityGrid(
                resolution_m=float(ncfg["grid_resolution_m"]),
                width_m=float(ncfg["grid_width_m"]),
                height_m=float(ncfg["grid_height_m"]),
                origin_x_m=float(ncfg["grid_origin_x_m"]),
                origin_y_m=float(ncfg["grid_origin_y_m"]),
           )
            self._map_pubs[gas] = self.create_publisher(OccupancyGrid, str(topics[f"map_{gas}"]), 10)

        self._csv_path = Path(csv_path)
        self._csv_path.parent.mkdir(parents=True, exist_ok=True)
        self._csv_fh = self._csv_path.open("w", newline="", encoding="utf-8")
        self._csv_writer = csv.DictWriter(self._csv_fh, fieldnames=CSV_COLUMNS)
        self._csv_writer.writeheader()
        self._csv_fh.flush()

        sample_period = 1.0 / max(float(ncfg["sample_rate_hz"]), 1e-3)
        map_period = 1.0 / max(float(ncfg["map_rate_hz"]), 1e-3)
        self._sample_timer = self.create_timer(sample_period, self._on_sample_timer)
        self._map_timer = self.create_timer(map_period, self._on_map_timer)

    def _on_gt_pose(self, msg: PoseStamped) -> None:
        self._latest_gt_pose = msg

    def _lookup_tf(self, target_frame: str, source_frame: str) -> TransformStamped | None:
        if self._tf_lookup_override is not None:
            return self._tf_lookup_override(target_frame, source_frame)
        if self._tf_buffer is None:
            return None
        try:
            return self._tf_buffer.lookup_transform(target_frame, source_frame, Time())
        except Exception:
            return None

    def _sensor_world_xyz(self, gt_pose: PoseStamped, child_frame: str) -> tuple[float, float, float]:
        """Compute true world XYZ of child_frame from GT base_link pose + static TF base_link->child_frame."""
        p = gt_pose.pose.position
        q = gt_pose.pose.orientation
        tf_msg = self._lookup_tf(self.base_frame, child_frame)
        if tf_msg is None:
            return float(p.x), float(p.y), float(p.z)
        t = tf_msg.transform.translation
        rx, ry, rz = _rotate_vec_by_quat(float(t.x), float(t.y), float(t.z), float(q.x), float(q.y), float(q.z), float(q.w))
        return float(p.x) + rx, float(p.y) + ry, float(p.z) + rz

    def _on_sample_timer(self) -> None:
        now_s = self.get_clock().now().nanoseconds * 1e-9
        self.step_once(now_s)

    def step_once(self, now_s: float) -> dict[str, Any] | None:
        """Execute one sampling, sensor-model, flag-evaluation, grid-update, and CSV-log step."""
        if self._latest_gt_pose is None:
            return None

        if self._start_t_s is None:
            self._start_t_s = now_s
            dt_s = 1.0 / max(float(self.cfg["node"]["sample_rate_hz"]), 1e-3)
        else:
            dt_s = max(0.0, now_s - (self._last_sample_t_s or now_s))
        self._last_sample_t_s = now_s
        elapsed_s = max(0.0, now_s - self._start_t_s)

        gx, gy, gz = self._sensor_world_xyz(self._latest_gt_pose, self.gas_cluster_frame)
        tx, ty, tz = self._sensor_world_xyz(self._latest_gt_pose, self.temp_frame)

        gas_true = self.field.sample(gx, gy, gz, t_s=elapsed_s)
        temp_true = self.field.sample(tx, ty, tz, t_s=elapsed_s)

        readings = self.sensors.step(dt_s, gas_true, temp_true)

        # Screening flags computed from SENSOR readings (what the robot sees)
        sensor_flags = self.evaluator.evaluate(
            ch4_ppm=readings["mq4"].est_value,
            co_ppm=readings["mq7"].est_value,
            h2s_ppm=readings["mq136"].est_value,
            o2_pct=readings["ao03"].est_value,
            validity={
                "ch4": readings["mq4"].valid,
                "co": readings["mq7"].valid,
                "h2s": readings["mq136"].valid,
                "o2": readings["ao03"].valid,
            },
       )
        # Reference screening flags from TRUE field (logged only for offline scoring)
        true_flags = self.evaluator.evaluate(
            ch4_ppm=gas_true.ch4_ppm,
            co_ppm=gas_true.co_ppm,
            h2s_ppm=gas_true.h2s_ppm,
            o2_pct=gas_true.o2_pct,
       )

        # Publish raw sensor messages (standard ROS messages only)
        self._pub_mq4.publish(Float32(data=float(readings["mq4"].raw_value)))
        self._pub_mq7.publish(Float32(data=float(readings["mq7"].raw_value)))
        self._pub_mq136.publish(Float32(data=float(readings["mq136"].raw_value)))
        self._pub_ao03.publish(Float32(data=float(readings["ao03"].raw_value)))

        temp_msg = Temperature()
        temp_msg.header.stamp = self.get_clock().now().to_msg()
        temp_msg.header.frame_id = self.temp_frame
        temp_msg.temperature = float(readings["mcp9808"].raw_value)
        temp_msg.variance = self._temp_noise_var
        self._pub_temp.publish(temp_msg)

        payload = sensor_flags.to_dict()
        payload["sim_only"] = True
        payload["time_s"] = round(elapsed_s, 3)
        payload["sensors"] = {
            name: {
                "raw_value": None if math.isnan(r.raw_value) else round(r.raw_value, 4),
                "raw_unit": r.raw_unit,
                "valid": r.valid,
                "reason": r.reason,
            }
            for name, r in readings.items()
        }
        self._pub_flags.publish(String(data=json.dumps(payload, sort_keys=True)))

        # Update per-gas OccupancyGrids using map -> base_link TF (SLAM/EKF pose, NOT ground truth)
        est_tf = self._lookup_tf(self.map_frame, self.base_frame)
        x_est = float("nan")
        y_est = float("nan")
        if est_tf is not None:
            x_est = float(est_tf.transform.translation.x)
            y_est = float(est_tf.transform.translation.y)
            for gas in ("ch4", "co", "h2s", "o2"):
                gflag = sensor_flags.per_gas[gas]
                if gflag.valid:
                    self._grids[gas].update(x_est, y_est, gflag.severity_0_100)

        row = {
            "time_s": f"{elapsed_s:.3f}",
            "x_est": "" if math.isnan(x_est) else f"{x_est:.4f}",
            "y_est": "" if math.isnan(y_est) else f"{y_est:.4f}",
            "x_true": f"{gx:.4f}",
            "y_true": f"{gy:.4f}",
            "z_gas_true": f"{gz:.4f}",
            "z_temp_true": f"{tz:.4f}",
            "ch4_true_ppm": f"{gas_true.ch4_ppm:.4f}",
            "co_true_ppm": f"{gas_true.co_ppm:.4f}",
            "h2s_true_ppm": f"{gas_true.h2s_ppm:.4f}",
            "o2_true_pct": f"{gas_true.o2_pct:.4f}",
            "temp_true_c": f"{temp_true.temp_c:.4f}",
            "mq4_raw_v": f"{readings['mq4'].raw_value:.5f}",
            "mq7_raw_v": f"{readings['mq7'].raw_value:.5f}",
            "mq136_raw_v": f"{readings['mq136'].raw_value:.5f}",
            "ao03_raw_ma": f"{readings['ao03'].raw_value:.6f}",
            "mcp9808_raw_c": f"{readings['mcp9808'].raw_value:.4f}",
            "ch4_est_ppm": f"{readings['mq4'].est_value:.4f}",
            "co_est_ppm": f"{readings['mq7'].est_value:.4f}",
            "h2s_est_ppm": f"{readings['mq136'].est_value:.4f}",
            "o2_est_pct": f"{readings['ao03'].est_value:.4f}",
            "temp_est_c": f"{readings['mcp9808'].est_value:.4f}",
            "mq4_valid": int(readings["mq4"].valid),
            "mq7_valid": int(readings["mq7"].valid),
            "mq136_valid": int(readings["mq136"].valid),
            "ao03_valid": int(readings["ao03"].valid),
            "mcp9808_valid": int(readings["mcp9808"].valid),
            "ch4_flag_level": sensor_flags.per_gas["ch4"].level,
            "co_flag_level": sensor_flags.per_gas["co"].level,
            "h2s_flag_level": sensor_flags.per_gas["h2s"].level,
            "o2_flag_level": sensor_flags.per_gas["o2"].level,
            "ch4_flag_label": sensor_flags.per_gas["ch4"].label,
            "co_flag_label": sensor_flags.per_gas["co"].label,
            "h2s_flag_label": sensor_flags.per_gas["h2s"].label,
            "o2_flag_label": sensor_flags.per_gas["o2"].label,
            "ch4_true_level": true_flags.per_gas["ch4"].level,
            "co_true_level": true_flags.per_gas["co"].level,
            "h2s_true_level": true_flags.per_gas["h2s"].level,
            "o2_true_level": true_flags.per_gas["o2"].level,
            "profile": self.evaluator.profile_name,
        }
        self._csv_writer.writerow(row)
        self._csv_fh.flush()
        return payload

    def publish_maps(self) -> None:
        """Publish all four per-gas OccupancyGrid maps."""
        stamp = self.get_clock().now().to_msg()
        for gas, grid in self._grids.items():
            self._map_pubs[gas].publish(grid.to_msg(stamp, self.map_frame))

    def _on_map_timer(self) -> None:
        self.publish_maps()

    def destroy_node(self) -> bool:
        try:
            self._csv_fh.flush()
            self._csv_fh.close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GasSimNode()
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
