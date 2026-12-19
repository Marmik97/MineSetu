"""ROS 2 node wrapper for downward-ToF cliff detection (sim & hardware reusable, no GT)."""

import math
from pathlib import Path
import struct

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2, PointField, Range
from std_msgs.msg import Bool, Float32
import tf2_ros
import yaml

from rover_nav.cliff_logic import (
    CliffSensorMount,
    evaluate_cliff_sensor,
    fuse_cliff_sensors,
    low_pass_pitch,
    pitch_from_accel,
)


def _pitch_from_quat(x: float, y: float, z: float, w: float) -> float:
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    return math.asin(sinp)


def _pack_pointcloud2(frame_id: str, stamp, pts_xy: tuple[tuple[float, float], ...], z_m: float) -> PointCloud2:
    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.height = 1
    msg.width = len(pts_xy)
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * len(pts_xy)
    msg.is_dense = True
    if pts_xy:
        buf = bytearray(msg.row_step)
        for i, (px, py) in enumerate(pts_xy):
            struct.pack_into("<fff", buf, i * 12, float(px), float(py), float(z_m))
        msg.data = bytes(buf)
    else:
        msg.data = b""
    return msg


class CliffDetectorNode(Node):
    """Detects pits/drop-offs from downward ToFs + IMU pitch and publishes /cliff_points & /cliff_detected."""

    def __init__(self) -> None:
        super().__init__("cliff_detector")
        self.declare_parameter("config_file", "")
        cfg_arg = self.get_parameter("config_file").get_parameter_value().string_value.strip()
        cfg = self._load_config(cfg_arg)
        c = cfg["cliff_detector"]

        self._base_frame: str = str(c["base_frame"])
        self._front_bumper_x_m: float = float(c["front_bumper_x_m"])
        self._range_margin_m: float = float(c["range_margin_m"])
        self._pitch_alpha: float = float(c["pitch_lpf_alpha"])
        self._max_pitch_rad: float = float(c["max_pitch_rad"])
        self._use_cone_bottom: bool = bool(c["use_cone_bottom_ray"])
        self._def_mx: float = float(c["default_mount_x_m"])
        self._def_mz: float = float(c["default_mount_z_m"])
        self._def_tilt: float = float(c["default_tilt_rad"])
        self._def_vfov: float = float(c["default_vfov_rad"])
        self._cloud_z: float = float(c["cloud_z_m"])
        self._cloud_hw_y: float = float(c["cloud_half_width_y_m"])
        self._cloud_dx: float = float(c["cloud_depth_x_m"])
        self._cloud_step: float = float(c["cloud_step_m"])
        self._debounce_clear_s: float = float(c["debounce_clear_s"])
        self._sensor_timeout_s: float = float(c["sensor_timeout_s"])

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._mounts: dict[str, CliffSensorMount] = {}
        self._latest_ranges: dict[str, tuple[Range, float]] = {}
        self._pitch_rad: float = 0.0
        self._pitch_init: bool = False
        self._last_cliff_time: float | None = None
        self._last_cliff_dist: float = float("inf")

        rel_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._pub_cloud = self.create_publisher(PointCloud2, str(c["cliff_points_topic"]), rel_qos)
        self._pub_det = self.create_publisher(Bool, str(c["cliff_detected_topic"]), rel_qos)
        self._pub_dist = self.create_publisher(Float32, str(c["cliff_distance_topic"]), rel_qos)

        self.create_subscription(Imu, str(c["imu_topic"]), self._on_imu, qos_profile_sensor_data)
        self._tof_topics: list[str] = [str(t) for t in c["tof_topics"]]
        for tp in self._tof_topics:
            self.create_subscription(Range, tp, lambda msg, t=tp: self._on_tof(t, msg), qos_profile_sensor_data)

        rate_hz = max(1.0, float(c["publish_rate_hz"]))
        self.create_timer(1.0 / rate_hz, self._on_timer)

    @staticmethod
    def _load_config(cfg_arg: str) -> dict:
        if cfg_arg:
            p = Path(cfg_arg)
            if p.is_file():
                return yaml.safe_load(p.read_text(encoding="utf-8"))
        for cand in [Path.cwd() / "config" / "cliff_guard.yaml", *(par / "config" / "cliff_guard.yaml" for par in Path(__file__).resolve().parents)]:
            if cand.is_file():
                return yaml.safe_load(cand.read_text(encoding="utf-8"))
        raise FileNotFoundError("Could not locate config/cliff_guard.yaml; pass config_file parameter.")

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_imu(self, msg: Imu) -> None:
        raw_pitch = pitch_from_accel(
            float(msg.linear_acceleration.x),
            float(msg.linear_acceleration.y),
            float(msg.linear_acceleration.z),
            max_pitch_rad=self._max_pitch_rad,
       )
        self._pitch_rad = low_pass_pitch(self._pitch_rad if self._pitch_init else None, raw_pitch, self._pitch_alpha)
        self._pitch_init = True

    def _resolve_mount(self, topic: str, msg: Range) -> CliffSensorMount:
        if topic in self._mounts:
            return self._mounts[topic]
        frame = msg.header.frame_id.strip()
        vfov = float(msg.field_of_view) if msg.field_of_view > 1e-4 else self._def_vfov
        if frame:
            try:
                tf = self._tf_buffer.lookup_transform(self._base_frame, frame, rclpy.time.Time())
                t = tf.transform.translation
                q = tf.transform.rotation
                mount = CliffSensorMount(
                    name=topic,
                    mount_x_m=float(t.x),
                    mount_y_m=float(t.y),
                    mount_z_m=float(t.z),
                    tilt_rad=_pitch_from_quat(float(q.x), float(q.y), float(q.z), float(q.w)),
                    vfov_rad=vfov,
               )
                self._mounts[topic] = mount
                return mount
            except Exception:
                pass
        default_y = 0.1625 if "left" in topic else -0.1625
        return CliffSensorMount(
            name=topic,
            mount_x_m=self._def_mx,
            mount_y_m=default_y,
            mount_z_m=self._def_mz,
            tilt_rad=self._def_tilt,
            vfov_rad=vfov,
       )

    def _on_tof(self, topic: str, msg: Range) -> None:
        self._latest_ranges[topic] = (msg, self._now_s())

    def _on_timer(self) -> None:
        now_s = self._now_s()
        stamp = self.get_clock().now().to_msg()
        results = []
        for tp in self._tof_topics:
            entry = self._latest_ranges.get(tp)
            if entry is None:
                continue
            msg, rx_t = entry
            if now_s - rx_t > self._sensor_timeout_s:
                continue
            mount = self._resolve_mount(tp, msg)
            results.append(
                evaluate_cliff_sensor(
                    mount=mount,
                    measured_range_m=float(msg.range),
                    range_min_m=float(msg.min_range),
                    range_max_m=float(msg.max_range),
                    imu_pitch_rad=self._pitch_rad,
                    range_margin_m=self._range_margin_m,
                    front_bumper_x_m=self._front_bumper_x_m,
                    use_cone_bottom_ray=self._use_cone_bottom,
               )
           )

        fused = fuse_cliff_sensors(
            results,
            cloud_half_width_y_m=self._cloud_hw_y,
            cloud_depth_x_m=self._cloud_dx,
            cloud_step_m=self._cloud_step,
       )

        det = fused.cliff_detected
        dist = fused.min_distance_m
        if det:
            self._last_cliff_time = now_s
            self._last_cliff_dist = dist
        elif self._last_cliff_time is not None and (now_s - self._last_cliff_time) < self._debounce_clear_s:
            det = True
            dist = self._last_cliff_dist

        self._pub_det.publish(Bool(data=det))
        self._pub_dist.publish(Float32(data=float(dist)))
        if fused.cliff_points_xy:
            self._pub_cloud.publish(_pack_pointcloud2(self._base_frame, stamp, fused.cliff_points_xy, self._cloud_z))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CliffDetectorNode()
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
