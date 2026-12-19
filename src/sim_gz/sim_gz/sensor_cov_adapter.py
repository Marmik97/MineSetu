"""Sim-layer adapter: stamp realistic covariances on /wheel/odom & /imu/data and optional odom yaw_scale_error."""

import math
from pathlib import Path

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
import yaml


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class SensorCovAdapterNode(Node):
    """Stamps sensor covariances from config/sensors.yaml and applies sim.odom.yaw_scale_error."""

    def __init__(self) -> None:
        super().__init__("sensor_cov_adapter")
        self.declare_parameter("rover_config", "")
        self.declare_parameter("sensors_config", "")

        rover_cfg = yaml.safe_load(Path(self.get_parameter("rover_config").value).read_text(encoding="utf-8"))
        sensors_cfg = yaml.safe_load(Path(self.get_parameter("sensors_config").value).read_text(encoding="utf-8"))

        self._yaw_scale = float(rover_cfg.get("sim", {}).get("odom", {}).get("yaw_scale_error", {}).get("value", 1.0))
        self._apply_scale = abs(self._yaw_scale - 1.0) > 1e-9
        self._prev_raw_yaw: float | None = None
        self._scaled_yaw: float = 0.0

        wo = sensors_cfg["wheel_odom"]
        xy_var = float(wo["pose_xy_stddev_m"]["value"]) ** 2
        yaw_var = float(wo["pose_yaw_stddev_rad"]["value"]) ** 2
        vx_var = float(wo["vx_noise_stddev_mps"]["value"]) ** 2
        vyaw_var = float(wo["vyaw_noise_stddev_radps"]["value"]) ** 2

        self._odom_pose_cov = [0.0] * 36
        for idx, val in ((0, xy_var), (7, xy_var), (14, xy_var), (21, yaw_var), (28, yaw_var), (35, yaw_var)):
            self._odom_pose_cov[idx] = val

        self._odom_twist_cov = [0.0] * 36
        for idx, val in ((0, vx_var), (7, vx_var), (14, vx_var), (21, vyaw_var), (28, vyaw_var), (35, vyaw_var)):
            self._odom_twist_cov[idx] = val

        imu = sensors_cfg["bno085"]
        gyro_var = float(imu["gyro_noise_stddev_radps"]["value"]) ** 2
        accel_var = float(imu["accel_noise_stddev_mps2"]["value"]) ** 2

        self._imu_ori_cov = [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self._imu_ang_cov = [gyro_var, 0.0, 0.0, 0.0, gyro_var, 0.0, 0.0, 0.0, gyro_var]
        self._imu_acc_cov = [accel_var, 0.0, 0.0, 0.0, accel_var, 0.0, 0.0, 0.0, accel_var]

        pub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._odom_pub = self.create_publisher(Odometry, "/wheel/odom", pub_qos)
        self._imu_pub = self.create_publisher(Imu, "/imu/data", pub_qos)

        self.create_subscription(Odometry, "/sim/wheel_odom_raw", self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, "/sim/imu_raw", self._on_imu, qos_profile_sensor_data)

    def _on_odom(self, msg: Odometry) -> None:
        if self._apply_scale:
            q = msg.pose.pose.orientation
            raw_yaw = _yaw_from_quat(q.x, q.y, q.z, q.w)
            if self._prev_raw_yaw is None:
                self._scaled_yaw = raw_yaw
            else:
                dy = math.atan2(math.sin(raw_yaw - self._prev_raw_yaw), math.cos(raw_yaw - self._prev_raw_yaw))
                self._scaled_yaw += dy * self._yaw_scale
            self._prev_raw_yaw = raw_yaw
            msg.pose.pose.orientation.x = 0.0
            msg.pose.pose.orientation.y = 0.0
            msg.pose.pose.orientation.z = math.sin(self._scaled_yaw / 2.0)
            msg.pose.pose.orientation.w = math.cos(self._scaled_yaw / 2.0)
            msg.twist.twist.angular.z *= self._yaw_scale

        msg.pose.covariance = self._odom_pose_cov
        msg.twist.covariance = self._odom_twist_cov
        self._odom_pub.publish(msg)

    def _on_imu(self, msg: Imu) -> None:
        msg.orientation_covariance = self._imu_ori_cov
        msg.angular_velocity_covariance = self._imu_ang_cov
        msg.linear_acceleration_covariance = self._imu_acc_cov
        self._imu_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SensorCovAdapterNode()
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
