"""LiDAR angular FOV masking node: /scan_raw -> /scan.

Masked rays are set to NaN (explicitly ignored by karto_sdk::OccupancyGrid::AddScan
in /opt/ros/humble/include/karto_sdk/Karto.h:6169).
"""

import math
from pathlib import Path
from typing import Sequence

import yaml

VALID_FOV_MODES = ("360", "front180", "custom_sectors")


def normalize_deg(angle_deg: float) -> float:
    """Wrap angle in degrees to (-180.0, 180.0]."""
    wrapped = (angle_deg + 180.0) % 360.0 - 180.0
    return 180.0 if wrapped == -180.0 else wrapped


def _angle_in_sector(angle_deg: float, start_deg: float, end_deg: float) -> bool:
    """Check whether angle_deg falls in [start_deg, end_deg] modulo 360 deg."""
    a = angle_deg % 360.0
    s = start_deg % 360.0
    e = end_deg % 360.0
    if s <= e:
        return s <= a <= e
    return a >= s or a <= e


def mask_ranges(
    ranges: Sequence[float],
    angle_min_rad: float,
    angle_increment_rad: float,
    fov_mode: str,
    front180_half_angle_deg: float = 90.0,
    masked_sectors_deg: Sequence[Sequence[float]] = (),
    masked_value: float = float("nan"),
) -> list[float]:
    """Return masked copy of ranges preserving length. 0 deg = forward in lidar_link."""
    if fov_mode not in VALID_FOV_MODES:
        raise ValueError(f"Unsupported fov_mode {fov_mode!r}; expected one of {VALID_FOV_MODES}")
    if fov_mode == "360":
        return list(ranges)

    out = list(ranges)
    for idx in range(len(out)):
        ang_deg = normalize_deg(math.degrees(angle_min_rad + idx * angle_increment_rad))
        if fov_mode == "front180":
            if abs(ang_deg) > front180_half_angle_deg:
                out[idx] = masked_value
        elif fov_mode == "custom_sectors":
            for sec in masked_sectors_deg:
                if _angle_in_sector(ang_deg, float(sec[0]), float(sec[1])):
                    out[idx] = masked_value
                    break
    return out


def _parse_masked_value(raw: object) -> float:
    if isinstance(raw, str):
        low = raw.strip().lower()
        if low == "nan":
            return float("nan")
        if low in ("inf", "+inf"):
            return float("inf")
        return float(low)
    return float(raw)


def _default_mask_config() -> Path:
    candidates = [Path.cwd() / "config" / "lidar_mask.yaml"]
    candidates.extend(parent / "config" / "lidar_mask.yaml" for parent in Path(__file__).resolve().parents)
    for cand in candidates:
        if cand.is_file():
            return cand
    raise FileNotFoundError("Could not locate config/lidar_mask.yaml; pass config_file parameter.")


def main(args=None) -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class ScanMaskNode(Node):
        """Subscribes to /scan_raw and publishes angularly masked /scan."""

        def __init__(self) -> None:
            super().__init__("scan_mask_node")
            self.declare_parameter("config_file", "")
            self.declare_parameter("fov_mode", "")

            raw_cfg = self.get_parameter("config_file").get_parameter_value().string_value.strip()
            cfg_path = Path(raw_cfg) if raw_cfg else _default_mask_config()
            with cfg_path.open("r", encoding="utf-8") as fh:
                cfg = yaml.safe_load(fh)

            override_mode = self.get_parameter("fov_mode").get_parameter_value().string_value.strip()
            self._fov_mode = override_mode if override_mode else str(cfg["fov_mode"])
            if self._fov_mode not in VALID_FOV_MODES:
                raise ValueError(f"Invalid fov_mode: {self._fov_mode!r}")

            self._front_half_deg = float(cfg["front180_half_angle_deg"])
            self._masked_sectors = cfg.get("masked_sectors_deg", [])
            self._masked_value = _parse_masked_value(cfg.get("masked_value", "nan"))

            # Publish RELIABLE so slam_toolbox (default SensorData/Reliable compatible) receives all scans.
            pub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
            self._pub = self.create_publisher(LaserScan, "/scan", pub_qos)
            self._sub = self.create_subscription(
                LaserScan,
                "/scan_raw",
                self._on_scan,
                qos_profile_sensor_data,
           )
            self.get_logger().info(
                f"scan_mask_node active: fov_mode={self._fov_mode}, masked_value={self._masked_value}"
           )

        def _on_scan(self, msg: LaserScan) -> None:
            out = LaserScan()
            out.header = msg.header
            out.angle_min = msg.angle_min
            out.angle_max = msg.angle_max
            out.angle_increment = msg.angle_increment
            out.time_increment = msg.time_increment
            out.scan_time = msg.scan_time
            out.range_min = msg.range_min
            out.range_max = msg.range_max
            out.intensities = list(msg.intensities)
            out.ranges = mask_ranges(
                msg.ranges,
                msg.angle_min,
                msg.angle_increment,
                self._fov_mode,
                front180_half_angle_deg=self._front_half_deg,
                masked_sectors_deg=self._masked_sectors,
                masked_value=self._masked_value,
           )
            self._pub.publish(out)

    rclpy.init(args=args)
    node = ScanMaskNode()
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
