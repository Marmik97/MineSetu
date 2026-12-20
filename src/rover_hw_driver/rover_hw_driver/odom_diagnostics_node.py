"""Odometry and EKF diagnostics node: checks covariance sanity and flags wheel-vs-gyro yaw disagreement."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
import yaml


@dataclass(frozen=True)
class OdomDiagReport:
    """Snapshot of covariance sanity and wheel-encoder vs gyro agreement."""

    wheel_cov_ok: bool
    imu_cov_ok: bool
    ekf_cov_ok: bool
    disagreement_active: bool
    mean_yaw_diff_radps: float
    slip_ratio_wheel_over_gyro: float | None
    message: str


def _check_positive_finite(cov: Sequence[float], indices: Sequence[int], max_val: float = 1e4) -> bool:
    for idx in indices:
        if idx >= len(cov):
            return False
        v = float(cov[idx])
        if not math.isfinite(v) or v <= 0.0 or v > max_val:
            return False
    return True


class OdomDiagnosticsEngine:
    """Pure-Python evaluator for sensor/EKF covariance sanity and encoder-vs-gyro disagreement."""

    def __init__(
        self,
        disagreement_thresh_radps: float = 0.18,
        min_turn_rate_radps: float = 0.08,
        window_samples: int = 15,
        max_ekf_pose_var: float = 25.0,
    ) -> None:
        self.disagreement_thresh_radps = float(disagreement_thresh_radps)
        self.min_turn_rate_radps = float(min_turn_rate_radps)
        self.max_ekf_pose_var = float(max_ekf_pose_var)
        self._diffs: deque[float] = deque(maxlen=max(3, int(window_samples)))
        self._ratios: deque[float] = deque(maxlen=max(3, int(window_samples)))

        self._wheel_cov_ok = False
        self._imu_cov_ok = False
        self._ekf_cov_ok = False
        self._latest_wheel_wz: float | None = None
        self._latest_gyro_wz: float | None = None

    def on_wheel_odom(self, twist_cov: Sequence[float], wz_radps: float) -> None:
        self._wheel_cov_ok = _check_positive_finite(twist_cov, (0, 35), max_val=100.0) and math.isfinite(wz_radps)
        self._latest_wheel_wz = float(wz_radps)
        self._update_pair()

    def on_imu(self, ang_vel_cov: Sequence[float], accel_cov: Sequence[float], gz_radps: float) -> None:
        self._imu_cov_ok = (
            _check_positive_finite(ang_vel_cov, (8,), max_val=10.0)
            and _check_positive_finite(accel_cov, (0, 4, 8), max_val=100.0)
            and math.isfinite(gz_radps)
        )
        self._latest_gyro_wz = float(gz_radps)
        self._update_pair()

    def on_ekf_odom(self, pose_cov: Sequence[float], twist_cov: Sequence[float]) -> None:
        self._ekf_cov_ok = _check_positive_finite(
            pose_cov, (0, 7, 35), max_val=self.max_ekf_pose_var
        ) and _check_positive_finite(twist_cov, (0, 35), max_val=25.0)

    def _update_pair(self) -> None:
        if self._latest_wheel_wz is None or self._latest_gyro_wz is None:
            return
        w_wh = self._latest_wheel_wz
        w_gy = self._latest_gyro_wz
        self._diffs.append(abs(w_wh - w_gy))
        if abs(w_gy) >= self.min_turn_rate_radps:
            self._ratios.append(w_wh / w_gy)

    def evaluate(self) -> OdomDiagReport:
        mean_diff = sum(self._diffs) / len(self._diffs) if self._diffs else 0.0
        mean_ratio = sum(self._ratios) / len(self._ratios) if self._ratios else None
        disagree = len(self._diffs) >= self._diffs.maxlen and mean_diff > self.disagreement_thresh_radps

        issues: list[str] = []
        if not self._wheel_cov_ok:
            issues.append("wheel_cov_invalid_or_missing")
        if not self._imu_cov_ok:
            issues.append("imu_cov_invalid_or_missing")
        if not self._ekf_cov_ok:
            issues.append("ekf_cov_invalid_or_missing")
        if disagree:
            issues.append(f"yaw_rate_disagreement({mean_diff:.3f}rad/s)")

        return OdomDiagReport(
            wheel_cov_ok=self._wheel_cov_ok,
            imu_cov_ok=self._imu_cov_ok,
            ekf_cov_ok=self._ekf_cov_ok,
            disagreement_active=disagree,
            mean_yaw_diff_radps=mean_diff,
            slip_ratio_wheel_over_gyro=mean_ratio,
            message="ok" if not issues else ", ".join(issues),
        )


class OdomDiagnosticsNode(Node):
    """ROS 2 wrapper publishing /odom/diagnostics and /diagnostics."""

    def __init__(self) -> None:
        super().__init__("odom_diagnostics")
        self.declare_parameter("config_file", "")
        self.declare_parameter("wheel_odom_topic", "/wheel/odom")
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("ekf_odom_topic", "/odometry/filtered")

        cfg_arg = self.get_parameter("config_file").get_parameter_value().string_value.strip()
        dcfg = self._load_cfg(cfg_arg)

        self.engine = OdomDiagnosticsEngine(
            disagreement_thresh_radps=float(dcfg.get("disagreement_thresh_radps", 0.18)),
            min_turn_rate_radps=float(dcfg.get("min_turn_rate_radps", 0.08)),
            window_samples=int(dcfg.get("window_samples", 15)),
            max_ekf_pose_var=float(dcfg.get("max_ekf_pose_var", 25.0)),
        )

        w_topic = self.get_parameter("wheel_odom_topic").get_parameter_value().string_value
        i_topic = self.get_parameter("imu_topic").get_parameter_value().string_value
        e_topic = self.get_parameter("ekf_odom_topic").get_parameter_value().string_value

        self._pub_json = self.create_publisher(String, "/odom/diagnostics", 10)
        self._pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)

        self.create_subscription(Odometry, w_topic, self._on_wheel, qos_profile_sensor_data)
        self.create_subscription(Imu, i_topic, self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, e_topic, self._on_ekf, qos_profile_sensor_data)
        self.create_timer(0.5, self._on_timer)

    @staticmethod
    def _load_cfg(cfg_arg: str) -> dict[str, Any]:
        for cand in [
            Path(cfg_arg) if cfg_arg else Path("/nonexistent"),
            Path.cwd() / "config" / "hw" / "driver_hw.yaml",
            *(par / "config" / "hw" / "driver_hw.yaml" for par in Path(__file__).resolve().parents),
        ]:
            if cand.is_file():
                raw = yaml.safe_load(cand.read_text(encoding="utf-8")) or {}
                return raw.get("odom_diagnostics", {})
        return {}

    def _on_wheel(self, msg: Odometry) -> None:
        self.engine.on_wheel_odom(msg.twist.covariance, float(msg.twist.twist.angular.z))

    def _on_imu(self, msg: Imu) -> None:
        self.engine.on_imu(
            msg.angular_velocity_covariance,
            msg.linear_acceleration_covariance,
            float(msg.angular_velocity.z),
        )

    def _on_ekf(self, msg: Odometry) -> None:
        self.engine.on_ekf_odom(msg.pose.covariance, msg.twist.covariance)

    def _on_timer(self) -> None:
        rep = self.engine.evaluate()
        payload = {
            "wheel_cov_ok": rep.wheel_cov_ok,
            "imu_cov_ok": rep.imu_cov_ok,
            "ekf_cov_ok": rep.ekf_cov_ok,
            "disagreement_active": rep.disagreement_active,
            "mean_yaw_diff_radps": round(rep.mean_yaw_diff_radps, 4),
            "slip_ratio_wheel_over_gyro": None
            if rep.slip_ratio_wheel_over_gyro is None
            else round(rep.slip_ratio_wheel_over_gyro, 3),
            "message": rep.message,
        }
        self._pub_json.publish(String(data=json.dumps(payload, sort_keys=True)))

        darr = DiagnosticArray()
        darr.header.stamp = self.get_clock().now().to_msg()
        st = DiagnosticStatus()
        st.name = "odom_diagnostics"
        st.hardware_id = "ekf_odometry_monitor"
        if rep.disagreement_active or not (rep.wheel_cov_ok and rep.imu_cov_ok and rep.ekf_cov_ok):
            st.level = DiagnosticStatus.WARN
        else:
            st.level = DiagnosticStatus.OK
        st.message = rep.message
        st.values = [KeyValue(key=k, value=str(v)) for k, v in payload.items()]
        darr.status.append(st)
        self._pub_diag.publish(darr)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdomDiagnosticsNode()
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
