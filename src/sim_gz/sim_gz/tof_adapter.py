"""Convert Gazebo narrow-ray LaserScan/PointCloud2 topics for config-driven ToF sensors into sensor_msgs/Range."""

import math
from pathlib import Path
import random
import struct

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, Range
import yaml


def _default_sensors_config() -> Path:
    candidates = [Path.cwd() / "config" / "sensors.yaml"]
    candidates.extend(parent / "config" / "sensors.yaml" for parent in Path(__file__).resolve().parents)
    for cand in candidates:
        if cand.is_file():
            return cand
    raise FileNotFoundError("Could not locate config/sensors.yaml; pass sensors_config parameter.")


class TofAdapterNode(Node):
    """Adapts /sim/tof/<name>_scan (LaserScan) -> configured /tof/<name> (Range)."""

    def __init__(self) -> None:
        super().__init__("tof_adapter")
        self.declare_parameter("sensors_config", "")
        raw_cfg = self.get_parameter("sensors_config").get_parameter_value().string_value.strip()
        cfg_path = Path(raw_cfg) if raw_cfg else _default_sensors_config()
        with cfg_path.open("r", encoding="utf-8") as fh:
            scfg = yaml.safe_load(fh)

        self._rng = random.Random(0)
        self._pubs = {}
        self._meta = {}
        self._subs = []
        for entry in scfg["tof_sensors"]:
            name = entry["name"]
            spec = scfg[entry["spec"]]
            v_samples = int(spec.get("vertical_samples", {}).get("value", 1))
            self._meta[name] = {
                "frame": entry["frame"],
                "fov_rad": math.radians(float(spec["fov_deg"]["value"])),
                "min_range": float(spec["range_min_m"]["value"]),
                "max_range": float(spec["range_max_m"]["value"]),
                "noise_rel": float(spec.get("range_noise_rel", {}).get("value", 0.0)),
            }
            out_topic = entry["topic"]
            self._pubs[name] = self.create_publisher(Range, out_topic, qos_profile_sensor_data)
            if v_samples > 1:
                in_topic = f"/sim/tof/{name}_scan/points"
                self._subs.append(
                    self.create_subscription(
                        PointCloud2,
                        in_topic,
                        lambda msg, n=name: self._on_cloud(n, msg),
                        qos_profile_sensor_data,
                   )
               )
            else:
                in_topic = f"/sim/tof/{name}_scan"
                self._subs.append(
                    self.create_subscription(
                        LaserScan,
                        in_topic,
                        lambda msg, n=name: self._on_scan(n, msg),
                        qos_profile_sensor_data,
                   )
               )

    def _publish_range(self, name: str, header, valid: list[float], had_too_close: bool = False) -> None:
        meta = self._meta[name]
        min_r = meta["min_range"]
        max_r = meta["max_range"]
        out = Range()
        out.header = header
        out.header.frame_id = meta["frame"]
        out.radiation_type = Range.INFRARED
        out.field_of_view = meta["fov_rad"]
        out.min_range = min_r
        out.max_range = max_r
        if valid:
            r_val = float(min(valid))
            noise_rel = meta["noise_rel"]
            if noise_rel > 0.0:
                r_val = max(min_r, min(max_r, r_val + self._rng.gauss(0.0, noise_rel * r_val)))
            out.range = r_val
        elif had_too_close:
            out.range = min_r
        else:
            out.range = float("inf")
        self._pubs[name].publish(out)

    def _on_scan(self, name: str, scan: LaserScan) -> None:
        meta = self._meta[name]
        min_r, max_r = meta["min_range"], meta["max_range"]
        valid = [r for r in scan.ranges if math.isfinite(r) and min_r <= r <= max_r]
        had_too_close = any((r == float("-inf")) or (math.isfinite(r) and 0.0 <= r < min_r) for r in scan.ranges)
        self._publish_range(name, scan.header, valid, had_too_close=had_too_close)

    def _on_cloud(self, name: str, cloud: PointCloud2) -> None:
        meta = self._meta[name]
        min_r, max_r = meta["min_range"], meta["max_range"]
        offsets = {f.name: f.offset for f in cloud.fields}
        ox, oy, oz = offsets["x"], offsets["y"], offsets["z"]
        step = cloud.point_step
        data = cloud.data
        n_pts = cloud.width * cloud.height
        valid: list[float] = []
        had_too_close = False
        for i in range(n_pts):
            base = i * step
            x = struct.unpack_from("<f", data, base + ox)[0]
            y = struct.unpack_from("<f", data, base + oy)[0]
            z = struct.unpack_from("<f", data, base + oz)[0]
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                r = math.sqrt(x * x + y * y + z * z)
                if min_r <= r <= max_r:
                    valid.append(r)
                elif 0.0 <= r < min_r:
                    had_too_close = True
            elif x == float("-inf") or y == float("-inf") or z == float("-inf"):
                had_too_close = True
        self._publish_range(name, cloud.header, valid, had_too_close=had_too_close)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TofAdapterNode()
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
