"""ROS 2 hardware base_driver node talking to Board A (motion) and Board B (sense) over UART."""

from __future__ import annotations

import json
import math
from pathlib import Path
import time
from typing import Any

from builtin_interfaces.msg import Time as RosTime
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist, TwistWithCovarianceStamped, Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rover_interfaces.msg import Event
from sensor_msgs.msg import BatteryState, Imu, Range, Temperature
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import SetBool, Trigger
import yaml

from rover_hw_driver.clock_sync import MinDelayClockSync
from rover_hw_driver.imu_calibration import StartupGyroBiasEstimator, StationaryDetector
from rover_hw_driver.kinematics import (
    CommandShaper,
    DiffDriveParams,
    WheelOdometryIntegrator,
    wheel_ticks_to_twist,
)
from rover_hw_driver.protocol import (
    ACTION_ARM,
    ACTION_DISARM,
    ACTION_ESTOP,
    FAULT_CODE_ESTOP,
    FAULT_CODE_WATCHDOG,
    FAULT_SEV_ERROR,
    MSG_ARM_ESTOP,
    MSG_CMD,
    MSG_CONFIG,
    MSG_FAULT,
    MSG_HEARTBEAT,
    MSG_SENSORS,
    MSG_STATE,
    NODE_PI,
    PROTO_VERSION,
    SENS_ERR_MCP9808,
    SENS_ERR_TOF_CLIFF_L,
    SENS_ERR_TOF_CLIFF_R,
    SENS_ERR_TOF_FWD_L,
    SENS_ERR_TOF_FWD_R,
    STATE_FLAG_ESTOP_LATCHED,
    STATE_FLAG_FAULT_ACTIVE,
    TEMP_INVALID_CENTI_C,
    TOF_INVALID_MM,
    TOF_STATUS_I2C_ERROR,
    TOF_STATUS_TIMEOUT,
    TOF_STATUS_VALID,
    ArmEstopMsg,
    CmdMsg,
    ConfigMsg,
    FaultMsg,
    FrameParser,
    HeartbeatMsg,
    SensorsMsg,
    StateMsg,
    encode_frame,
)
from rover_hw_driver.transport import SerialTransport, Transport


def _float_to_ros_time(t_s: float) -> RosTime:
    t_clamped = max(0.0, float(t_s))
    sec = int(math.floor(t_clamped))
    nanosec = int(round((t_clamped - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    msg = RosTime()
    msg.sec = sec
    msg.nanosec = nanosec
    return msg


def _load_driver_config(cfg_arg: str) -> dict[str, Any]:
    if cfg_arg:
        p = Path(cfg_arg)
        if p.is_file():
            return yaml.safe_load(p.read_text(encoding="utf-8"))
    for cand in [
        Path.cwd() / "config" / "hw" / "driver_hw.yaml",
        *(par / "config" / "hw" / "driver_hw.yaml" for par in Path(__file__).resolve().parents),
    ]:
        if cand.is_file():
            return yaml.safe_load(cand.read_text(encoding="utf-8"))
    raise FileNotFoundError("Could not locate config/hw/driver_hw.yaml; pass config_file parameter.")


class BaseDriverNode(Node):
    """UART hardware interface node for Board A (motion + IMU) and Board B (gas + temp + ToF)."""

    def __init__(
        self,
        *,
        config_override: dict[str, Any] | None = None,
        motion_transport: Transport | None = None,
        sense_transport: Transport | None = None,
    ) -> None:
        super().__init__("base_driver")
        self.declare_parameter("config_file", "")
        self.declare_parameter("motion_port", "")
        self.declare_parameter("sense_port", "")
        self.declare_parameter("baudrate", 0)
        self.declare_parameter("enable_motion", True)
        self.declare_parameter("enable_sense", True)
        self.declare_parameter("cmd_vel_topic", "")

        cfg_arg = self.get_parameter("config_file").get_parameter_value().string_value.strip()
        cfg_root = config_override if config_override is not None else _load_driver_config(cfg_arg)
        cfg = cfg_root["base_driver"]

        m_port = self.get_parameter("motion_port").get_parameter_value().string_value.strip() or str(cfg["motion_port"])
        s_port = self.get_parameter("sense_port").get_parameter_value().string_value.strip() or str(cfg["sense_port"])
        baud_override = int(self.get_parameter("baudrate").value)
        baud = baud_override if baud_override > 0 else int(cfg["baudrate"])
        self._enable_motion = bool(self.get_parameter("enable_motion").value)
        self._enable_sense = bool(self.get_parameter("enable_sense").value)
        cmd_topic = (
            self.get_parameter("cmd_vel_topic").get_parameter_value().string_value.strip()
            or str(cfg.get("cmd_vel_topic", "/cmd_vel_nav"))
        )

        kin_cfg = cfg["kinematics"]
        self.kin_params = DiffDriveParams(
            wheel_radius_m=float(kin_cfg["wheel_radius_m"]),
            effective_track_separation_m=float(kin_cfg["effective_track_separation_m"]),
            counts_per_wheel_rev=float(kin_cfg["counts_per_wheel_rev"]),
            max_linear_vel_mps=float(kin_cfg["max_linear_vel_mps"]),
            min_linear_vel_mps=float(kin_cfg["min_linear_vel_mps"]),
            max_angular_vel_radps=float(kin_cfg["max_angular_vel_radps"]),
            max_linear_accel_mps2=float(kin_cfg["max_linear_accel_mps2"]),
            max_linear_decel_mps2=float(kin_cfg["max_linear_decel_mps2"]),
            max_angular_accel_radps2=float(kin_cfg["max_angular_accel_radps2"]),
            max_angular_decel_radps2=float(kin_cfg["max_angular_decel_radps2"]),
            cmd_timeout_s=float(cfg["cmd_timeout_s"]),
            left_sign=int(kin_cfg.get("left_encoder_sign", 1)),
            right_sign=int(kin_cfg.get("right_encoder_sign", 1)),
        )
        self.shaper = CommandShaper(self.kin_params)
        self.odom_integrator = WheelOdometryIntegrator(self.kin_params)

        imu_cal_cfg = cfg["imu_calibration"]
        self.gyro_bias_est = StartupGyroBiasEstimator(
            duration_s=float(imu_cal_cfg["startup_bias_duration_s"]),
            min_samples=int(imu_cal_cfg["startup_bias_min_samples"]),
            max_raw_gyro_radps=float(imu_cal_cfg["max_stationary_gyro_radps"]),
            max_wheel_vel_mps=float(imu_cal_cfg["max_stationary_wheel_vel_mps"]),
            max_gyro_span_radps=float(imu_cal_cfg["max_stationary_gyro_span_radps"]),
        )
        stat_cfg = cfg["stationary_detector"]
        self.stationary_det = StationaryDetector(
            window_s=float(stat_cfg["window_s"]),
            wheel_vel_eps_mps=float(stat_cfg["wheel_vel_eps_mps"]),
            cmd_vel_eps=float(stat_cfg["cmd_vel_eps"]),
            gyro_eps_radps=float(stat_cfg["gyro_eps_radps"]),
        )

        mcu_pi_cfg = cfg["mcu_pi_controller"]
        self._board_a_config = ConfigMsg(
            kp=float(mcu_pi_cfg["kp"]),
            ki=float(mcu_pi_cfg["ki"]),
            kf=float(mcu_pi_cfg["kf"]),
            max_accel_ticks_s2=float(mcu_pi_cfg["max_accel_ticks_s2"]),
            deadband_pwm=float(mcu_pi_cfg["deadband_pwm"]),
            watchdog_timeout_ms=int(mcu_pi_cfg["watchdog_timeout_ms"]),
            enable_closed_loop=bool(mcu_pi_cfg["enable_closed_loop"]),
        )

        self._hb_rate_hz = float(cfg.get("heartbeat_rate_hz", 10.0))
        self._hb_timeout_s = float(cfg.get("heartbeat_timeout_s", 0.50))
        self._cmd_rate_hz = float(cfg.get("cmd_send_rate_hz", 50.0))
        self._reconnect_interval_s = float(cfg.get("reconnect_interval_s", 1.0))

        # Covariance matrices
        cov_cfg = cfg["covariances"]
        xy_var = float(cov_cfg["odom_pose_xy_stddev_m"]) ** 2
        yaw_var = float(cov_cfg["odom_pose_yaw_stddev_rad"]) ** 2
        vx_var = float(cov_cfg["odom_vx_stddev_mps"]) ** 2
        vyaw_var = float(cov_cfg["odom_vyaw_stddev_radps"]) ** 2
        self._odom_pose_cov = [0.0] * 36
        for idx, val in ((0, xy_var), (7, xy_var), (14, 1e3), (21, 1e3), (28, 1e3), (35, yaw_var)):
            self._odom_pose_cov[idx] = val
        self._odom_twist_cov = [0.0] * 36
        for idx, val in ((0, vx_var), (7, 1e-3), (14, 1e3), (21, 1e3), (28, 1e3), (35, vyaw_var)):
            self._odom_twist_cov[idx] = val

        gyro_var = float(cov_cfg["imu_gyro_stddev_radps"]) ** 2
        accel_var = float(cov_cfg["imu_accel_stddev_mps2"]) ** 2
        self._imu_ori_cov = [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self._imu_ang_cov = [gyro_var, 0.0, 0.0, 0.0, gyro_var, 0.0, 0.0, 0.0, gyro_var]
        self._imu_acc_cov = [accel_var, 0.0, 0.0, 0.0, accel_var, 0.0, 0.0, 0.0, accel_var]
        self._temp_var = float(cov_cfg.get("temp_stddev_c", 0.25)) ** 2

        zvel_var = float(stat_cfg.get("zero_vel_stddev", 1e-3)) ** 2
        self._zero_vel_cov = [0.0] * 36
        for idx in (0, 7, 14, 21, 28, 35):
            self._zero_vel_cov[idx] = zvel_var

        # ToF channel metadata: [cliff_left, cliff_right, fwd_left, fwd_right]
        tof_cfg = cfg["tof_channels"]
        self._tof_meta = [
            {
                "name": str(ch["name"]),
                "topic": str(ch["topic"]),
                "frame": str(ch["frame"]),
                "fov_rad": math.radians(float(ch["fov_deg"])),
                "min_range_m": float(ch["min_range_m"]),
                "max_range_m": float(ch["max_range_m"]),
                "err_mask": err_bit,
            }
            for ch, err_bit in zip(
                tof_cfg,
                (SENS_ERR_TOF_CLIFF_L, SENS_ERR_TOF_CLIFF_R, SENS_ERR_TOF_FWD_L, SENS_ERR_TOF_FWD_R),
            )
        ]

        # Battery voltage parameters
        bat_cfg = cfg["battery"]
        self._bat_min_v = float(bat_cfg["empty_voltage_v"])
        self._bat_max_v = float(bat_cfg["full_voltage_v"])

        # Transports and parsers
        self._motion_tx: Transport | None = (
            motion_transport if motion_transport is not None else (SerialTransport(m_port, baud) if self._enable_motion else None)
        )
        self._sense_tx: Transport | None = (
            sense_transport if sense_transport is not None else (SerialTransport(s_port, baud) if self._enable_sense else None)
        )
        self._motion_parser = FrameParser()
        self._sense_parser = FrameParser()
        self._motion_clock = MinDelayClockSync()
        self._sense_clock = MinDelayClockSync()
        self._motion_seq = 0
        self._sense_seq = 0
        self._last_reconnect_try_s = 0.0

        # Heartbeat tracking
        self._motion_hb_tx_map: dict[int, float] = {}
        self._sense_hb_tx_map: dict[int, float] = {}
        self._last_motion_mcu_us: int = 0
        self._last_sense_mcu_us: int = 0
        self._last_motion_rx_s: float | None = None
        self._last_sense_rx_s: float | None = None
        self._motion_config_sent = False

        # Arm / Estop / Fault state
        self._armed = False
        self._estop_latched = False
        self._active_fault_code = 0
        self._last_state_flags = 0
        self._last_battery_v = 0.0
        self._last_cmd_step_s = time.monotonic()
        self._bias_published = False

        # Publishers & subscribers
        rel_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._pub_odom = self.create_publisher(Odometry, "/odom", rel_qos)
        self._pub_wheel_odom = self.create_publisher(Odometry, "/wheel/odom", rel_qos)
        self._pub_imu = self.create_publisher(Imu, "/imu/data", rel_qos)
        self._pub_bias_ready = self.create_publisher(Bool, "/imu/bias_ready", latched_qos)
        self._pub_bias_vec = self.create_publisher(Vector3Stamped, "/imu/gyro_bias", latched_qos)
        self._pub_zero_vel = self.create_publisher(TwistWithCovarianceStamped, "/odom/zero_vel", rel_qos)
        self._pub_battery = self.create_publisher(BatteryState, "/battery", rel_qos)
        self._pub_enc_raw = self.create_publisher(String, "/hw/enc_raw", 10)
        self._pub_gas_raw = self.create_publisher(String, "/hw/gas_raw", 10)
        self._pub_adc_mv = [
            self.create_publisher(Float32, f"/hw/adc/{ch}_mv", 10)
            for ch in ("mq4", "mq7", "mq136", "ao03")
        ]
        self._pub_temp = self.create_publisher(Temperature, "/gas/temp", 10)
        self._pub_tofs = [
            self.create_publisher(Range, meta["topic"], qos_profile_sensor_data)
            for meta in self._tof_meta
        ]
        self._pub_events = self.create_publisher(Event, "/events", 10)
        self._pub_link_metrics = self.create_publisher(String, "/hw/link_metrics", 10)
        self._pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)

        self._pub_bias_ready.publish(Bool(data=False))

        self.create_subscription(Twist, cmd_topic, self._on_cmd_vel, 10)
        self._srv_arm = self.create_service(SetBool, "/arm", self._on_arm_srv)
        self._srv_estop = self.create_service(Trigger, "/estop", self._on_estop_srv)

        self._try_open_transports(time.monotonic())

        self.create_timer(0.002, self._poll_serial)
        self.create_timer(1.0 / max(1.0, self._cmd_rate_hz), self._on_cmd_timer)
        self.create_timer(1.0 / max(1.0, self._hb_rate_hz), self._on_heartbeat_timer)
        self.create_timer(0.5, self._on_diag_timer)

    @property
    def armed(self) -> bool:
        return self._armed

    @property
    def estop_latched(self) -> bool:
        return self._estop_latched

    @property
    def motion_clock(self) -> MinDelayClockSync:
        return self._motion_clock

    @property
    def sense_clock(self) -> MinDelayClockSync:
        return self._sense_clock

    def _ros_now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _mono_to_ros_stamp(self, mono_s: float, mono_now_s: float) -> RosTime:
        ros_now = self._ros_now_s()
        return _float_to_ros_time(ros_now + (mono_s - mono_now_s))

    def _emit_event(self, level: int, code: str, payload: dict[str, Any]) -> None:
        ev = Event()
        ev.stamp = self.get_clock().now().to_msg()
        ev.source = "base_driver"
        ev.level = level
        ev.code = code
        ev.payload_json = json.dumps(payload, sort_keys=True)
        self._pub_events.publish(ev)

    def _try_open_transports(self, now_mono: float) -> None:
        if (now_mono - self._last_reconnect_try_s) < self._reconnect_interval_s:
            return
        self._last_reconnect_try_s = now_mono
        if self._motion_tx is not None and not self._motion_tx.is_open:
            try:
                self._motion_tx.open()
                self._motion_config_sent = False
                self.get_logger().info(f"Opened motion transport: {self._motion_tx.endpoint_name}")
            except Exception as exc:
                self.get_logger().debug(f"Motion transport open deferred ({self._motion_tx.endpoint_name}): {exc}")
        if self._sense_tx is not None and not self._sense_tx.is_open:
            try:
                self._sense_tx.open()
                self.get_logger().info(f"Opened sense transport: {self._sense_tx.endpoint_name}")
            except Exception as exc:
                self.get_logger().debug(f"Sense transport open deferred ({self._sense_tx.endpoint_name}): {exc}")

    def _send_motion_frame(self, msg_type: int, payload: bytes) -> bool:
        if self._motion_tx is None or not self._motion_tx.is_open:
            return False
        seq = self._motion_seq & 0xFF
        self._motion_seq = (self._motion_seq + 1) & 0xFF
        try:
            self._motion_tx.write(encode_frame(msg_type, seq, payload))
            return True
        except Exception as exc:
            self.get_logger().error(f"Motion UART write failed: {exc}")
            self._motion_tx.close()
            self._disarm_internal("motion_uart_write_error")
            return False

    def _send_sense_frame(self, msg_type: int, payload: bytes) -> bool:
        if self._sense_tx is None or not self._sense_tx.is_open:
            return False
        seq = self._sense_seq & 0xFF
        self._sense_seq = (self._sense_seq + 1) & 0xFF
        try:
            self._sense_tx.write(encode_frame(msg_type, seq, payload))
            return True
        except Exception as exc:
            self.get_logger().warn(f"Sense UART write failed: {exc}")
            self._sense_tx.close()
            return False

    def _disarm_internal(self, reason: str) -> None:
        was_armed = self._armed
        self._armed = False
        self.shaper.reset_zero()
        if self._motion_tx is not None and self._motion_tx.is_open:
            self._send_motion_frame(MSG_CMD, CmdMsg(0.0, 0.0).pack())
            self._send_motion_frame(MSG_ARM_ESTOP, ArmEstopMsg(ACTION_DISARM, False).pack())
        if was_armed:
            self.get_logger().warn(f"Motors disarmed: {reason}")
            self._emit_event(Event.LEVEL_WARN, "MOTORS_DISARMED", {"reason": reason})

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.shaper.update_command(float(msg.linear.x), float(msg.angular.z), time.monotonic())

    def _on_arm_srv(self, req: SetBool.Request, resp: SetBool.Response) -> SetBool.Response:
        now_mono = time.monotonic()
        if not req.data:
            self._disarm_internal("arm_service_false")
            resp.success = True
            resp.message = "disarmed"
            return resp

        if self._motion_tx is None or not self._motion_tx.is_open:
            resp.success = False
            resp.message = "cannot arm: motion board port is not open"
            return resp

        if self._last_motion_rx_s is None or (now_mono - self._last_motion_rx_s) > self._hb_timeout_s:
            resp.success = False
            resp.message = "cannot arm: motion board heartbeat missing or timed out"
            return resp

        if not self.gyro_bias_est.ready:
            resp.success = False
            resp.message = "cannot arm: startup 3s stationary gyro-bias estimation has not finished"
            return resp

        non_recoverable_fault = self._active_fault_code & ~(FAULT_CODE_WATCHDOG | FAULT_CODE_ESTOP)
        if non_recoverable_fault != 0:
            resp.success = False
            resp.message = f"cannot arm: active MCU hardware fault 0x{non_recoverable_fault:04X}"
            return resp

        self._send_motion_frame(MSG_CONFIG, self._board_a_config.pack())
        ok = self._send_motion_frame(MSG_ARM_ESTOP, ArmEstopMsg(ACTION_ARM, clear_latched=True).pack())
        if not ok:
            resp.success = False
            resp.message = "cannot arm: failed to transmit ARM frame"
            return resp

        self._estop_latched = False
        self._active_fault_code = 0
        self._armed = True
        self.shaper.reset_zero()
        self.get_logger().info("Motors ARMED.")
        self._emit_event(Event.LEVEL_INFO, "MOTORS_ARMED", {})
        resp.success = True
        resp.message = "armed"
        return resp

    def _on_estop_srv(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        self._estop_latched = True
        self._armed = False
        self.shaper.reset_zero()
        self._send_motion_frame(MSG_CMD, CmdMsg(0.0, 0.0).pack())
        self._send_motion_frame(MSG_ARM_ESTOP, ArmEstopMsg(ACTION_ESTOP, clear_latched=False).pack())
        self.get_logger().error("Software ESTOP latched; call /arm true to clear and re-arm.")
        self._emit_event(Event.LEVEL_CRITICAL, "SOFTWARE_ESTOP_LATCHED", {})
        resp.success = True
        resp.message = "software estop latched; call /arm true to re-arm"
        return resp

    def poll_once(self) -> None:
        """Non-blocking serial poll step (exposed for deterministic unit tests)."""
        self._poll_serial()

    def _poll_serial(self) -> None:
        now_mono = time.monotonic()
        self._try_open_transports(now_mono)

        if self._motion_tx is not None and self._motion_tx.is_open:
            try:
                chunk = self._motion_tx.read(1024)
            except Exception as exc:
                self.get_logger().error(f"Motion UART read error: {exc}")
                self._motion_tx.close()
                self._disarm_internal("motion_uart_read_error")
                chunk = b""
            if chunk:
                for frame in self._motion_parser.feed(chunk):
                    self._handle_motion_frame(frame.msg_type, frame.payload, now_mono)

        if self._sense_tx is not None and self._sense_tx.is_open:
            try:
                chunk_b = self._sense_tx.read(1024)
            except Exception as exc:
                self.get_logger().warn(f"Sense UART read error: {exc}")
                self._sense_tx.close()
                chunk_b = b""
            if chunk_b:
                for frame in self._sense_parser.feed(chunk_b):
                    self._handle_sense_frame(frame.msg_type, frame.payload, now_mono)

        # Check motion heartbeat loss
        if self._armed:
            if self._last_motion_rx_s is None or (now_mono - self._last_motion_rx_s) > self._hb_timeout_s:
                self._disarm_internal("motion_heartbeat_timeout")

    def _handle_motion_frame(self, msg_type: int, payload: bytes, now_mono: float) -> None:
        self._last_motion_rx_s = now_mono
        if not self._motion_config_sent:
            self._motion_config_sent = self._send_motion_frame(MSG_CONFIG, self._board_a_config.pack())

        if msg_type == MSG_HEARTBEAT:
            hb = HeartbeatMsg.unpack(payload)
            self._last_motion_mcu_us = hb.sender_micros
            tx_t = self._motion_hb_tx_map.pop(hb.echo_micros, None)
            if tx_t is not None:
                self._motion_clock.update_from_heartbeat(tx_t, now_mono, hb.sender_micros)
        elif msg_type == MSG_STATE:
            st = StateMsg.unpack(payload)
            self._last_motion_mcu_us = st.mcu_micros
            self._process_state(st, now_mono)
        elif msg_type == MSG_FAULT:
            flt = FaultMsg.unpack(payload)
            self._active_fault_code = flt.fault_code
            self.get_logger().error(
                f"Board A FAULT: sev={flt.severity} code=0x{flt.fault_code:04X} detail={flt.detail}"
            )
            self._emit_event(
                Event.LEVEL_ERROR,
                "MCU_MOTION_FAULT",
                {"severity": flt.severity, "fault_code": flt.fault_code, "detail": flt.detail},
            )
            if flt.severity >= FAULT_SEV_ERROR and self._armed:
                self._disarm_internal(f"board_a_fault_0x{flt.fault_code:04X}")

    def _handle_sense_frame(self, msg_type: int, payload: bytes, now_mono: float) -> None:
        self._last_sense_rx_s = now_mono
        if msg_type == MSG_HEARTBEAT:
            hb = HeartbeatMsg.unpack(payload)
            self._last_sense_mcu_us = hb.sender_micros
            tx_t = self._sense_hb_tx_map.pop(hb.echo_micros, None)
            if tx_t is not None:
                self._sense_clock.update_from_heartbeat(tx_t, now_mono, hb.sender_micros)
        elif msg_type == MSG_SENSORS:
            sens = SensorsMsg.unpack(payload)
            self._last_sense_mcu_us = sens.mcu_micros
            self._process_sensors(sens, now_mono)
        elif msg_type == MSG_FAULT:
            flt = FaultMsg.unpack(payload)
            self.get_logger().warn(
                f"Board B FAULT: sev={flt.severity} code=0x{flt.fault_code:04X} detail={flt.detail}"
            )
            self._emit_event(
                Event.LEVEL_WARN,
                "MCU_SENSE_FAULT",
                {"severity": flt.severity, "fault_code": flt.fault_code, "detail": flt.detail},
            )

    def _process_state(self, st: StateMsg, now_mono: float) -> None:
        corrected_mono_s = self._motion_clock.mcu_to_host_time_s(st.mcu_micros, now_mono)
        stamp = self._mono_to_ros_stamp(corrected_mono_s, now_mono)

        self._last_state_flags = st.flags
        self._last_battery_v = st.battery_v

        if self._armed and (st.flags & (STATE_FLAG_FAULT_ACTIVE | STATE_FLAG_ESTOP_LATCHED)):
            if st.flags & STATE_FLAG_ESTOP_LATCHED:
                self._estop_latched = True
            self._disarm_internal(f"mcu_state_flags_0x{st.flags:04X}")

        # Wheel kinematics & odometry (no TF published; EKF owns odom->base_link TF)
        x, y, yaw = self.odom_integrator.update_counts(st.enc_left, st.enc_right)
        vx, wz = wheel_ticks_to_twist(st.vel_left_ticks_s, st.vel_right_ticks_s, self.kin_params)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = math.sin(yaw * 0.5)
        odom.pose.pose.orientation.w = math.cos(yaw * 0.5)
        odom.pose.covariance = self._odom_pose_cov
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        odom.twist.covariance = self._odom_twist_cov
        self._pub_odom.publish(odom)
        self._pub_wheel_odom.publish(odom)

        self._pub_enc_raw.publish(
            String(
                data=json.dumps(
                    {
                        "mcu_micros": st.mcu_micros,
                        "enc_left": st.enc_left,
                        "enc_right": st.enc_right,
                        "vel_left_ticks_s": round(st.vel_left_ticks_s, 3),
                        "vel_right_ticks_s": round(st.vel_right_ticks_s, 3),
                        "flags": st.flags,
                    }
                )
            )
        )

        # Startup 3 s gyro-bias estimator
        just_finished = self.gyro_bias_est.add_sample(
            corrected_mono_s, st.gyro_x_rad_s, st.gyro_y_rad_s, st.gyro_z_rad_s, wheel_vx_mps=vx
        )
        if just_finished and not self._bias_published:
            self._bias_published = True
            bx, by, bz = self.gyro_bias_est.bias
            self.get_logger().info(
                f"Startup gyro-bias estimation complete: bias=({bx:.5f}, {by:.5f}, {bz:.5f}) rad/s"
            )
            self._pub_bias_ready.publish(Bool(data=True))
            bmsg = Vector3Stamped()
            bmsg.header.stamp = stamp
            bmsg.header.frame_id = "imu_link"
            bmsg.vector.x = bx
            bmsg.vector.y = by
            bmsg.vector.z = bz
            self._pub_bias_vec.publish(bmsg)

        cgx, cgy, cgz = self.gyro_bias_est.correct(st.gyro_x_rad_s, st.gyro_y_rad_s, st.gyro_z_rad_s)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = "imu_link"
        imu.orientation_covariance = self._imu_ori_cov
        imu.angular_velocity.x = cgx
        imu.angular_velocity.y = cgy
        imu.angular_velocity.z = cgz
        imu.angular_velocity_covariance = self._imu_ang_cov
        imu.linear_acceleration.x = st.accel_x_mps2
        imu.linear_acceleration.y = st.accel_y_mps2
        imu.linear_acceleration.z = st.accel_z_mps2
        imu.linear_acceleration_covariance = self._imu_acc_cov
        self._pub_imu.publish(imu)

        # Stationary zero-velocity measurement for EKF
        is_stat = self.stationary_det.update(
            corrected_mono_s,
            wheel_vx_mps=vx,
            wheel_wz_radps=wz,
            cmd_vx_mps=self.shaper._current_vx,
            cmd_wz_radps=self.shaper._current_wz,
            corr_gx_radps=cgx,
            corr_gy_radps=cgy,
            corr_gz_radps=cgz,
            bias_ready=self.gyro_bias_est.ready,
        )
        if is_stat:
            zv = TwistWithCovarianceStamped()
            zv.header.stamp = stamp
            zv.header.frame_id = "base_link"
            zv.twist.covariance = self._zero_vel_cov
            self._pub_zero_vel.publish(zv)

        # Battery state
        bat = BatteryState()
        bat.header.stamp = stamp
        bat.header.frame_id = "base_link"
        bat.voltage = float(st.battery_v)
        bat.current = float("nan")
        bat.charge = float("nan")
        bat.capacity = float("nan")
        bat.design_capacity = float("nan")
        span = max(self._bat_max_v - self._bat_min_v, 1e-3)
        bat.percentage = float(min(max((st.battery_v - self._bat_min_v) / span, 0.0), 1.0))
        bat.present = st.battery_mv > 1000
        self._pub_battery.publish(bat)

    def _process_sensors(self, sens: SensorsMsg, now_mono: float) -> None:
        corrected_mono_s = self._sense_clock.mcu_to_host_time_s(sens.mcu_micros, now_mono)
        stamp = self._mono_to_ros_stamp(corrected_mono_s, now_mono)

        for idx, mv in enumerate(sens.adc_mv):
            self._pub_adc_mv[idx].publish(Float32(data=float(mv)))

        if sens.temp_centi_c != TEMP_INVALID_CENTI_C and not (sens.sensor_flags & SENS_ERR_MCP9808):
            tmsg = Temperature()
            tmsg.header.stamp = stamp
            tmsg.header.frame_id = "temp_link"
            tmsg.temperature = float(sens.temp_c)
            tmsg.variance = self._temp_var
            self._pub_temp.publish(tmsg)

        raw_payload = {
            "mcu_micros": sens.mcu_micros,
            "stamp_sec": stamp.sec + stamp.nanosec * 1e-9,
            "adc_raw": list(sens.adc_raw),
            "adc_mv": list(sens.adc_mv),
            "temp_c": None if math.isnan(sens.temp_c) else round(sens.temp_c, 3),
            "sensor_flags": sens.sensor_flags,
        }
        self._pub_gas_raw.publish(String(data=json.dumps(raw_payload)))

        for idx, meta in enumerate(self._tof_meta):
            status = sens.tof_status[idx]
            raw_mm = sens.tof_range_mm[idx]
            has_hw_err = bool(sens.sensor_flags & meta["err_mask"]) or status in (
                TOF_STATUS_TIMEOUT,
                TOF_STATUS_I2C_ERROR,
            )
            if has_hw_err or raw_mm == TOF_INVALID_MM:
                continue

            rmsg = Range()
            rmsg.header.stamp = stamp
            rmsg.header.frame_id = meta["frame"]
            rmsg.radiation_type = Range.INFRARED
            rmsg.field_of_view = meta["fov_rad"]
            rmsg.min_range = meta["min_range_m"]
            rmsg.max_range = meta["max_range_m"]

            if status == TOF_STATUS_VALID:
                r_m = raw_mm * 0.001
                if r_m < meta["min_range_m"]:
                    rmsg.range = meta["min_range_m"]
                elif r_m > meta["max_range_m"]:
                    rmsg.range = float("inf")
                else:
                    rmsg.range = float(r_m)
            else:
                # Out-of-range / signal-fail with healthy I2C -> no target within max_range
                rmsg.range = float("inf")

            self._pub_tofs[idx].publish(rmsg)

    def _on_cmd_timer(self) -> None:
        now_mono = time.monotonic()
        dt_s = max(1e-4, min(0.2, now_mono - self._last_cmd_step_s))
        self._last_cmd_step_s = now_mono
        _, _, left_ticks_s, right_ticks_s = self.shaper.step(now_mono, dt_s, armed=self._armed)
        if self._motion_tx is not None and self._motion_tx.is_open:
            self._send_motion_frame(MSG_CMD, CmdMsg(left_ticks_s, right_ticks_s).pack())

    def _on_heartbeat_timer(self) -> None:
        now_mono = time.monotonic()
        tx_us = int(now_mono * 1e6) & 0xFFFFFFFF

        if self._motion_tx is not None and self._motion_tx.is_open:
            if len(self._motion_hb_tx_map) > 32:
                self._motion_hb_tx_map.clear()
            self._motion_hb_tx_map[tx_us] = now_mono
            hb_a = HeartbeatMsg(
                version=PROTO_VERSION,
                node_id=NODE_PI,
                sender_micros=tx_us,
                echo_micros=self._last_motion_mcu_us,
            )
            self._send_motion_frame(MSG_HEARTBEAT, hb_a.pack())

        if self._sense_tx is not None and self._sense_tx.is_open:
            if len(self._sense_hb_tx_map) > 32:
                self._sense_hb_tx_map.clear()
            self._sense_hb_tx_map[tx_us] = now_mono
            hb_b = HeartbeatMsg(
                version=PROTO_VERSION,
                node_id=NODE_PI,
                sender_micros=tx_us,
                echo_micros=self._last_sense_mcu_us,
            )
            self._send_sense_frame(MSG_HEARTBEAT, hb_b.pack())

    def _on_diag_timer(self) -> None:
        now_mono = time.monotonic()
        m_alive = self._last_motion_rx_s is not None and (now_mono - self._last_motion_rx_s) <= self._hb_timeout_s
        s_alive = self._last_sense_rx_s is not None and (now_mono - self._last_sense_rx_s) <= self._hb_timeout_s

        metrics = {
            "armed": self._armed,
            "estop_latched": self._estop_latched,
            "gyro_bias_ready": self.gyro_bias_est.ready,
            "gyro_bias_radps": [round(v, 6) for v in self.gyro_bias_est.bias],
            "motion_link_alive": m_alive,
            "motion_offset_s": None if self._motion_clock.offset_s is None else round(self._motion_clock.offset_s, 6),
            "motion_latency_ms": None
            if self._motion_clock.one_way_latency_ms is None
            else round(self._motion_clock.one_way_latency_ms, 3),
            "motion_crc_errors": self._motion_parser.crc_errors,
            "sense_link_alive": s_alive,
            "sense_offset_s": None if self._sense_clock.offset_s is None else round(self._sense_clock.offset_s, 6),
            "sense_latency_ms": None
            if self._sense_clock.one_way_latency_ms is None
            else round(self._sense_clock.one_way_latency_ms, 3),
            "sense_crc_errors": self._sense_parser.crc_errors,
            "battery_v": round(self._last_battery_v, 3),
        }
        self._pub_link_metrics.publish(String(data=json.dumps(metrics, sort_keys=True)))

        darr = DiagnosticArray()
        darr.header.stamp = self.get_clock().now().to_msg()
        st = DiagnosticStatus()
        st.name = "base_driver"
        st.hardware_id = "esp32s3_uart_bridge"
        if self._estop_latched or self._active_fault_code != 0:
            st.level = DiagnosticStatus.ERROR
            st.message = "estop_or_fault"
        elif (self._enable_motion and not m_alive) or (self._enable_sense and not s_alive):
            st.level = DiagnosticStatus.WARN
            st.message = "link_waiting"
        else:
            st.level = DiagnosticStatus.OK
            st.message = "armed" if self._armed else "ready_disarmed"
        st.values = [KeyValue(key=k, value=str(v)) for k, v in metrics.items()]
        darr.status.append(st)
        self._pub_diag.publish(darr)

    def destroy_node(self) -> bool:
        try:
            self._disarm_internal("node_shutdown")
        except Exception:
            pass
        if self._motion_tx is not None:
            self._motion_tx.close()
        if self._sense_tx is not None:
            self._sense_tx.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BaseDriverNode()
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
