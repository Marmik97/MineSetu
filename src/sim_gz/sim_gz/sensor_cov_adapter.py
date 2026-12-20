"""Sim-layer adapter: stamp realistic covariances on /wheel/odom & /imu/data, with optional hw_profile degradation."""

from __future__ import annotations

from collections import deque
import math
from pathlib import Path
import random

from geometry_msgs.msg import Twist, TwistWithCovarianceStamped, Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
import yaml


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class SensorCovAdapterNode(Node):
    """Stamps sensor covariances and, when hw_profile:=true, simulates hardware encoder/gyro/latency effects."""

    def __init__(self) -> None:
        super().__init__("sensor_cov_adapter")
        self.declare_parameter("rover_config", "")
        self.declare_parameter("sensors_config", "")
        self.declare_parameter("hw_profile", False)
        self.declare_parameter("hw_profile_config", "")
        self.declare_parameter("hw_driver_config", "")
        self.declare_parameter("hw_enable_bias_cal", True)

        rover_cfg = yaml.safe_load(Path(self.get_parameter("rover_config").value).read_text(encoding="utf-8"))
        sensors_cfg = yaml.safe_load(Path(self.get_parameter("sensors_config").value).read_text(encoding="utf-8"))
        self._hw_profile = bool(self.get_parameter("hw_profile").value)
        self._hw_enable_bias_cal = bool(self.get_parameter("hw_enable_bias_cal").value)

        pub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._odom_pub = self.create_publisher(Odometry, "/wheel/odom", pub_qos)
        self._imu_pub = self.create_publisher(Imu, "/imu/data", pub_qos)

        if not self._hw_profile:
            self._yaw_scale = float(
                rover_cfg.get("sim", {}).get("odom", {}).get("yaw_scale_error", {}).get("value", 1.0)
            )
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
        else:
            self._init_hw_profile(pub_qos)

        self.create_subscription(Odometry, "/sim/wheel_odom_raw", self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, "/sim/imu_raw", self._on_imu, qos_profile_sensor_data)

    def _init_hw_profile(self, pub_qos: QoSProfile) -> None:
        from rover_hw_driver.imu_calibration import StartupGyroBiasEstimator, StationaryDetector

        hp_path = Path(self.get_parameter("hw_profile_config").value)
        drv_path = Path(self.get_parameter("hw_driver_config").value)
        hp = yaml.safe_load(hp_path.read_text(encoding="utf-8"))["hw_profile"]
        drv = yaml.safe_load(drv_path.read_text(encoding="utf-8"))["base_driver"]

        self._rng = random.Random(42)
        self._cmd_latency_s = float(hp["cmd_latency_s"])
        self._max_lin_v = float(hp["max_linear_vel_mps"])
        self._min_lin_v = float(hp["min_linear_vel_mps"])
        self._max_ang_w = float(hp["max_angular_vel_radps"])

        ec = hp["encoders"]
        self._wheel_r = float(ec["wheel_radius_m"])
        self._track_sep = float(ec["track_separation_m"])
        self._cpr = float(ec["counts_per_wheel_rev"])
        self._yaw_slip_scale = float(ec["yaw_slip_overread_scale"])
        self._lin_slip_scale = float(ec["linear_slip_scale"])
        self._enc_vel_noise = float(ec["vel_noise_stddev_mps"])
        self._mpt = (2.0 * math.pi * self._wheel_r) / self._cpr
        self._tpm = 1.0 / self._mpt

        ic = hp["imu"]
        gb = ic["injected_gyro_bias_radps"]
        self._inj_gyro_bias = (float(gb[0]), float(gb[1]), float(gb[2]))
        self._extra_gyro_noise = float(ic["extra_gyro_noise_stddev_radps"])
        self._extra_accel_noise = float(ic["extra_accel_noise_stddev_mps2"])

        cov = drv["covariances"]
        xy_var = float(cov["odom_pose_xy_stddev_m"]) ** 2
        yaw_var = float(cov["odom_pose_yaw_stddev_rad"]) ** 2
        vx_var = float(cov["odom_vx_stddev_mps"]) ** 2
        vyaw_var = float(cov["odom_vyaw_stddev_radps"]) ** 2
        self._odom_pose_cov = [0.0] * 36
        for idx, val in ((0, xy_var), (7, xy_var), (14, 1e3), (21, 1e3), (28, 1e3), (35, yaw_var)):
            self._odom_pose_cov[idx] = val
        self._odom_twist_cov = [0.0] * 36
        for idx, val in ((0, vx_var), (7, 1e-3), (14, 1e3), (21, 1e3), (28, 1e3), (35, vyaw_var)):
            self._odom_twist_cov[idx] = val

        gyro_var = float(cov["imu_gyro_stddev_radps"]) ** 2
        accel_var = float(cov["imu_accel_stddev_mps2"]) ** 2
        self._imu_ori_cov = [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self._imu_ang_cov = [gyro_var, 0.0, 0.0, 0.0, gyro_var, 0.0, 0.0, 0.0, gyro_var]
        self._imu_acc_cov = [accel_var, 0.0, 0.0, 0.0, accel_var, 0.0, 0.0, 0.0, accel_var]

        imu_cal = drv["imu_calibration"]
        self._bias_est = StartupGyroBiasEstimator(
            duration_s=float(ic.get("startup_bias_duration_s", imu_cal["startup_bias_duration_s"])),
            min_samples=int(imu_cal["startup_bias_min_samples"]),
            max_raw_gyro_radps=float(imu_cal["max_stationary_gyro_radps"]),
            max_wheel_vel_mps=float(imu_cal["max_stationary_wheel_vel_mps"]),
            max_gyro_span_radps=float(imu_cal["max_stationary_gyro_span_radps"]),
        )
        st_cfg = drv["stationary_detector"]
        self._stat_det = StationaryDetector(
            window_s=float(st_cfg["window_s"]),
            wheel_vel_eps_mps=float(st_cfg["wheel_vel_eps_mps"]),
            cmd_vel_eps=float(st_cfg["cmd_vel_eps"]),
            gyro_eps_radps=float(st_cfg["gyro_eps_radps"]),
        )
        zvar = float(st_cfg.get("zero_vel_stddev", 0.001)) ** 2
        self._zero_vel_cov = [0.0] * 36
        for idx in (0, 7, 14, 21, 28, 35):
            self._zero_vel_cov[idx] = zvar

        # Quantised encoder state
        self._prev_odom_t: float | None = None
        self._frac_ticks_l = 0.0
        self._frac_ticks_r = 0.0
        self._int_ticks_l = 0
        self._int_ticks_r = 0
        self._hw_x = 0.0
        self._hw_y = 0.0
        self._hw_yaw = 0.0
        self._latest_wheel_vx = 0.0
        self._latest_wheel_wz = 0.0
        self._latest_cmd_vx = 0.0
        self._latest_cmd_wz = 0.0
        self._bias_published = False

        latched_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self._hw_odom_alias_pub = self.create_publisher(Odometry, "/odom", pub_qos)
        self._zero_vel_pub = self.create_publisher(TwistWithCovarianceStamped, "/odom/zero_vel", pub_qos)
        self._bias_ready_pub = self.create_publisher(Bool, "/imu/bias_ready", latched_qos)
        self._bias_vec_pub = self.create_publisher(Vector3Stamped, "/imu/gyro_bias", latched_qos)
        self._cmd_hw_pub = self.create_publisher(Twist, "/sim/cmd_vel_hw", 10)
        self._bias_ready_pub.publish(Bool(data=not self._hw_enable_bias_cal))

        self._cmd_queue: deque[tuple[float, float, float]] = deque()
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_in_hw, 20)
        self.create_timer(0.01, self._flush_delayed_cmds)

    def _sim_now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd_in_hw(self, msg: Twist) -> None:
        now_s = self._sim_now_s()
        vx = max(self._min_lin_v, min(self._max_lin_v, float(msg.linear.x)))
        wz = max(-self._max_ang_w, min(self._max_ang_w, float(msg.angular.z)))
        self._latest_cmd_vx = vx
        self._latest_cmd_wz = wz
        self._cmd_queue.append((now_s + self._cmd_latency_s, vx, wz))

    def _flush_delayed_cmds(self) -> None:
        now_s = self._sim_now_s()
        if now_s <= 0.0:
            return
        if self._hw_enable_bias_cal and not self._bias_est.ready:
            # Refuse motion until 3 s startup gyro-bias calibration finishes
            self._cmd_queue.clear()
            self._cmd_hw_pub.publish(Twist())
            return

        ready_cmd: tuple[float, float] | None = None
        while self._cmd_queue and self._cmd_queue[0][0] <= now_s:
            _, vx, wz = self._cmd_queue.popleft()
            ready_cmd = (vx, wz)
        if ready_cmd is not None:
            tw = Twist()
            tw.linear.x = ready_cmd[0]
            tw.angular.z = ready_cmd[1]
            self._cmd_hw_pub.publish(tw)

    def _on_odom(self, msg: Odometry) -> None:
        if not self._hw_profile:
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
            return

        # hw_profile: apply slip scale, quantise to integer encoder ticks, add velocity noise
        t_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        raw_vx = float(msg.twist.twist.linear.x) * self._lin_slip_scale
        raw_wz = float(msg.twist.twist.angular.z) * self._yaw_slip_scale

        if self._prev_odom_t is None or t_s <= self._prev_odom_t:
            self._prev_odom_t = t_s
            return
        dt = min(0.2, t_s - self._prev_odom_t)
        self._prev_odom_t = t_s

        half_b = 0.5 * self._track_sep
        vl_true = raw_vx - raw_wz * half_b
        vr_true = raw_vx + raw_wz * half_b

        self._frac_ticks_l += vl_true * dt * self._tpm
        self._frac_ticks_r += vr_true * dt * self._tpm
        new_l = int(round(self._frac_ticks_l))
        new_r = int(round(self._frac_ticks_r))
        dl = new_l - self._int_ticks_l
        dr = new_r - self._int_ticks_r
        self._int_ticks_l = new_l
        self._int_ticks_r = new_r

        ds_l = dl * self._mpt
        ds_r = dr * self._mpt
        ds = 0.5 * (ds_l + ds_r)
        dyaw = (ds_r - ds_l) / self._track_sep
        mid_yaw = self._hw_yaw + 0.5 * dyaw
        self._hw_x += ds * math.cos(mid_yaw)
        self._hw_y += ds * math.sin(mid_yaw)
        self._hw_yaw = math.atan2(math.sin(self._hw_yaw + dyaw), math.cos(self._hw_yaw + dyaw))

        moving = abs(dl) > 0 or abs(dr) > 0
        nl = self._rng.gauss(0.0, self._enc_vel_noise) if moving else 0.0
        nr = self._rng.gauss(0.0, self._enc_vel_noise) if moving else 0.0
        vl_meas = (ds_l / dt) + nl
        vr_meas = (ds_r / dt) + nr
        vx_meas = 0.5 * (vl_meas + vr_meas)
        wz_meas = (vr_meas - vl_meas) / self._track_sep

        self._latest_wheel_vx = vx_meas
        self._latest_wheel_wz = wz_meas

        out = Odometry()
        out.header = msg.header
        out.header.frame_id = "odom"
        out.child_frame_id = "base_link"
        out.pose.pose.position.x = self._hw_x
        out.pose.pose.position.y = self._hw_y
        out.pose.pose.orientation.z = math.sin(self._hw_yaw * 0.5)
        out.pose.pose.orientation.w = math.cos(self._hw_yaw * 0.5)
        out.pose.covariance = self._odom_pose_cov
        out.twist.twist.linear.x = vx_meas
        out.twist.twist.angular.z = wz_meas
        out.twist.covariance = self._odom_twist_cov
        self._odom_pub.publish(out)
        self._hw_odom_alias_pub.publish(out)

    def _on_imu(self, msg: Imu) -> None:
        if not self._hw_profile:
            msg.orientation_covariance = self._imu_ori_cov
            msg.angular_velocity_covariance = self._imu_ang_cov
            msg.linear_acceleration_covariance = self._imu_acc_cov
            self._imu_pub.publish(msg)
            return

        t_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        gx = float(msg.angular_velocity.x) + self._inj_gyro_bias[0] + self._rng.gauss(0.0, self._extra_gyro_noise)
        gy = float(msg.angular_velocity.y) + self._inj_gyro_bias[1] + self._rng.gauss(0.0, self._extra_gyro_noise)
        gz = float(msg.angular_velocity.z) + self._inj_gyro_bias[2] + self._rng.gauss(0.0, self._extra_gyro_noise)

        if self._hw_enable_bias_cal and t_s > 0.0:
            done = self._bias_est.add_sample(t_s, gx, gy, gz, wheel_vx_mps=self._latest_wheel_vx)
            if done and not self._bias_published:
                self._bias_published = True
                bx, by, bz = self._bias_est.bias
                self.get_logger().info(
                    f"[hw_profile] Startup 3s gyro-bias complete: ({bx:.5f}, {by:.5f}, {bz:.5f}) rad/s"
                )
                self._bias_ready_pub.publish(Bool(data=True))
                bv = Vector3Stamped()
                bv.header = msg.header
                bv.vector.x = bx
                bv.vector.y = by
                bv.vector.z = bz
                self._bias_vec_pub.publish(bv)
            cgx, cgy, cgz = self._bias_est.correct(gx, gy, gz)
        else:
            cgx, cgy, cgz = gx, gy, gz

        out = Imu()
        out.header = msg.header
        out.orientation = msg.orientation
        out.orientation_covariance = self._imu_ori_cov
        out.angular_velocity.x = cgx
        out.angular_velocity.y = cgy
        out.angular_velocity.z = cgz
        out.angular_velocity_covariance = self._imu_ang_cov
        out.linear_acceleration.x = float(msg.linear_acceleration.x) + self._rng.gauss(0.0, self._extra_accel_noise)
        out.linear_acceleration.y = float(msg.linear_acceleration.y) + self._rng.gauss(0.0, self._extra_accel_noise)
        out.linear_acceleration.z = float(msg.linear_acceleration.z) + self._rng.gauss(0.0, self._extra_accel_noise)
        out.linear_acceleration_covariance = self._imu_acc_cov
        self._imu_pub.publish(out)

        if self._hw_enable_bias_cal and t_s > 0.0:
            is_stat = self._stat_det.update(
                t_s,
                wheel_vx_mps=self._latest_wheel_vx,
                wheel_wz_radps=self._latest_wheel_wz,
                cmd_vx_mps=self._latest_cmd_vx,
                cmd_wz_radps=self._latest_cmd_wz,
                corr_gx_radps=cgx,
                corr_gy_radps=cgy,
                corr_gz_radps=cgz,
                bias_ready=self._bias_est.ready,
            )
            if is_stat:
                zv = TwistWithCovarianceStamped()
                zv.header.stamp = msg.header.stamp
                zv.header.frame_id = "base_link"
                zv.twist.covariance = self._zero_vel_cov
                self._zero_vel_pub.publish(zv)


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
