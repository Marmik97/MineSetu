"""Software stand-in for ESP32-S3 Board A (motion) and Board B (sense) over POSIX PTYs.

Can be used:
  1. In-process inside pytest tests (`FakeBoardA`, `FakeBoardB`).
  2. Standalone from the CLI (`ros2 run rover_hw_driver fake_mcu` or `ros2 run rover_hw_driver fake_mcu --demo`)
     to run the full hardware driver + EKF + gas_adapter + odom_diagnostics stack on a laptop with zero hardware.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import random
import signal
import subprocess
import sys
import time

from rover_hw_driver.protocol import (
    ACTION_ARM,
    ACTION_DISARM,
    ACTION_ESTOP,
    FAULT_CODE_WATCHDOG,
    FAULT_SEV_WARN,
    MSG_ARM_ESTOP,
    MSG_CMD,
    MSG_CONFIG,
    MSG_FAULT,
    MSG_HEARTBEAT,
    MSG_SENSORS,
    MSG_STATE,
    NODE_BOARD_A_MOTION,
    NODE_BOARD_B_SENSE,
    PROTO_VERSION,
    STATE_FLAG_ARMED,
    STATE_FLAG_ESTOP_LATCHED,
    STATE_FLAG_FAULT_ACTIVE,
    STATE_FLAG_IMU_OK,
    STATE_FLAG_MOVING,
    STATE_FLAG_WATCHDOG_TIMEOUT,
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
from rover_hw_driver.transport import PtyTransport, Transport


class FakeBoardA:
    """In-process Board A (motion + BNO085 IMU) firmware stand-in."""

    def __init__(
        self,
        transport: Transport,
        *,
        wheel_radius_m: float = 0.063,
        effective_track_separation_m: float = 0.564,
        counts_per_wheel_rev: float = 1440.0,
        true_yaw_slip_factor: float = 0.87,
        gyro_bias_radps: tuple[float, float, float] = (0.005, -0.003, 0.014),
        gyro_noise_std: float = 0.001,
        mcu_clock_offset_us: int = 50_000_000,
        battery_mv: int = 12400,
        seed: int = 7,
    ) -> None:
        self.tx = transport
        self.parser = FrameParser()
        self.rng = random.Random(seed)
        self.wheel_radius_m = wheel_radius_m
        self.effective_track_separation_m = effective_track_separation_m
        self.counts_per_wheel_rev = counts_per_wheel_rev
        self.true_yaw_slip_factor = true_yaw_slip_factor
        self.gyro_bias = gyro_bias_radps
        self.gyro_noise_std = gyro_noise_std
        self.mcu_clock_offset_us = mcu_clock_offset_us
        self.battery_mv = battery_mv

        self.armed = False
        self.estop_latched = False
        self.fault_active = False
        self.watchdog_tripped = False
        self.watchdog_timeout_s = 0.250
        self.max_accel_ticks_s2 = 4500.0

        self.target_l_ticks_s = 0.0
        self.target_r_ticks_s = 0.0
        self.vel_l_ticks_s = 0.0
        self.vel_r_ticks_s = 0.0
        self._enc_l_f = 0.0
        self._enc_r_f = 0.0

        self._seq = 0
        self._boot_mono_s: float | None = None
        self._last_valid_pi_rx_s: float | None = None
        self._last_echo_us: int = 0
        self._last_state_s: float = 0.0
        self._last_hb_s: float = 0.0
        self.last_config: ConfigMsg | None = None

    @property
    def enc_left(self) -> int:
        return int(round(self._enc_l_f))

    @property
    def enc_right(self) -> int:
        return int(round(self._enc_r_f))

    def mcu_micros(self, now_s: float) -> int:
        if self._boot_mono_s is None:
            self._boot_mono_s = now_s
        return (int((now_s - self._boot_mono_s) * 1e6) + self.mcu_clock_offset_us) & 0xFFFFFFFF

    def _send(self, msg_type: int, payload: bytes) -> None:
        if not self.tx.is_open:
            return
        seq = self._seq & 0xFF
        self._seq = (self._seq + 1) & 0xFF
        self.tx.write(encode_frame(msg_type, seq, payload))

    def step(self, now_s: float, dt_s: float) -> None:
        if self._boot_mono_s is None:
            self._boot_mono_s = now_s

        # Read incoming frames from Pi
        chunk = self.tx.read(1024)
        if chunk:
            for frame in self.parser.feed(chunk):
                if frame.msg_type == MSG_HEARTBEAT:
                    hb = HeartbeatMsg.unpack(frame.payload)
                    self._last_valid_pi_rx_s = now_s
                    self._last_echo_us = hb.sender_micros
                    # Immediate heartbeat echo for accurate min-delay RTT measurement
                    reply = HeartbeatMsg(
                        version=PROTO_VERSION,
                        node_id=NODE_BOARD_A_MOTION,
                        sender_micros=self.mcu_micros(now_s),
                        echo_micros=self._last_echo_us,
                    )
                    self._send(MSG_HEARTBEAT, reply.pack())
                    self._last_hb_s = now_s
                elif frame.msg_type == MSG_CMD:
                    cmd = CmdMsg.unpack(frame.payload)
                    self._last_valid_pi_rx_s = now_s
                    self.watchdog_tripped = False
                    if self.armed and not self.estop_latched and not self.fault_active:
                        self.target_l_ticks_s = cmd.left_ticks_s
                        self.target_r_ticks_s = cmd.right_ticks_s
                    else:
                        self.target_l_ticks_s = 0.0
                        self.target_r_ticks_s = 0.0
                elif frame.msg_type == MSG_CONFIG:
                    cfg = ConfigMsg.unpack(frame.payload)
                    self.last_config = cfg
                    self.watchdog_timeout_s = max(0.05, cfg.watchdog_timeout_ms * 0.001)
                    self.max_accel_ticks_s2 = max(100.0, cfg.max_accel_ticks_s2)
                elif frame.msg_type == MSG_ARM_ESTOP:
                    ae = ArmEstopMsg.unpack(frame.payload)
                    self._last_valid_pi_rx_s = now_s
                    if ae.action == ACTION_ESTOP:
                        self.estop_latched = True
                        self.armed = False
                        self.target_l_ticks_s = 0.0
                        self.target_r_ticks_s = 0.0
                        self.vel_l_ticks_s = 0.0
                        self.vel_r_ticks_s = 0.0
                    elif ae.action == ACTION_DISARM:
                        self.armed = False
                        self.target_l_ticks_s = 0.0
                        self.target_r_ticks_s = 0.0
                    elif ae.action == ACTION_ARM:
                        if ae.clear_latched:
                            self.estop_latched = False
                            self.watchdog_tripped = False
                        if not self.estop_latched and not self.fault_active:
                            self.armed = True

        # 250 ms MCU watchdog
        if self._last_valid_pi_rx_s is None or (now_s - self._last_valid_pi_rx_s) > self.watchdog_timeout_s:
            if self.armed and not self.watchdog_tripped:
                self.watchdog_tripped = True
                flt = FaultMsg(
                    node_id=NODE_BOARD_A_MOTION,
                    severity=FAULT_SEV_WARN,
                    fault_code=FAULT_CODE_WATCHDOG,
                    detail=int(self.watchdog_timeout_s * 1000),
                    mcu_micros=self.mcu_micros(now_s),
                )
                self._send(MSG_FAULT, flt.pack())
            self.target_l_ticks_s = 0.0
            self.target_r_ticks_s = 0.0

        if not self.armed or self.estop_latched or self.fault_active:
            self.target_l_ticks_s = 0.0
            self.target_r_ticks_s = 0.0

        # First-order wheel velocity response with slew limit
        max_dv = self.max_accel_ticks_s2 * max(0.0, dt_s)
        for attr_v, tgt in (("vel_l_ticks_s", self.target_l_ticks_s), ("vel_r_ticks_s", self.target_r_ticks_s)):
            cur = getattr(self, attr_v)
            diff = tgt - cur
            if abs(diff) > max_dv:
                cur += max_dv if diff > 0 else -max_dv
            else:
                cur = tgt
            setattr(self, attr_v, cur)

        self._enc_l_f += self.vel_l_ticks_s * max(0.0, dt_s)
        self._enc_r_f += self.vel_r_ticks_s * max(0.0, dt_s)

        # True body yaw rate (including tracked skid-steer slip relative to encoder wheel speed)
        mpt = (2.0 * 3.141592653589793 * self.wheel_radius_m) / self.counts_per_wheel_rev
        vl = self.vel_l_ticks_s * mpt
        vr = self.vel_r_ticks_s * mpt
        wheel_wz = (vr - vl) / max(self.effective_track_separation_m, 1e-6)
        true_wz = wheel_wz * self.true_yaw_slip_factor

        # 50 Hz STATE
        if (now_s - self._last_state_s) >= 0.020 - 1e-6:
            self._last_state_s = now_s
            flags = STATE_FLAG_IMU_OK
            if self.armed:
                flags |= STATE_FLAG_ARMED
            if self.estop_latched:
                flags |= STATE_FLAG_ESTOP_LATCHED
            if self.watchdog_tripped:
                flags |= STATE_FLAG_WATCHDOG_TIMEOUT
            if self.fault_active:
                flags |= STATE_FLAG_FAULT_ACTIVE
            if abs(self.vel_l_ticks_s) > 1.0 or abs(self.vel_r_ticks_s) > 1.0:
                flags |= STATE_FLAG_MOVING

            gx = self.gyro_bias[0] + (self.rng.gauss(0.0, self.gyro_noise_std) if self.gyro_noise_std > 0 else 0.0)
            gy = self.gyro_bias[1] + (self.rng.gauss(0.0, self.gyro_noise_std) if self.gyro_noise_std > 0 else 0.0)
            gz = true_wz + self.gyro_bias[2] + (self.rng.gauss(0.0, self.gyro_noise_std) if self.gyro_noise_std > 0 else 0.0)

            st = StateMsg(
                mcu_micros=self.mcu_micros(now_s),
                enc_left=self.enc_left,
                enc_right=self.enc_right,
                vel_left_ticks_s=self.vel_l_ticks_s,
                vel_right_ticks_s=self.vel_r_ticks_s,
                gyro_x_rad_s=gx,
                gyro_y_rad_s=gy,
                gyro_z_rad_s=gz,
                accel_x_mps2=0.0,
                accel_y_mps2=0.0,
                accel_z_mps2=9.80665,
                flags=flags,
                battery_mv=self.battery_mv,
            )
            self._send(MSG_STATE, st.pack())

        # Autonomous 10 Hz HEARTBEAT fallback if Pi hasn't triggered one recently
        if (now_s - self._last_hb_s) >= 0.100 - 1e-6:
            self._last_hb_s = now_s
            hb = HeartbeatMsg(
                version=PROTO_VERSION,
                node_id=NODE_BOARD_A_MOTION,
                sender_micros=self.mcu_micros(now_s),
                echo_micros=self._last_echo_us,
            )
            self._send(MSG_HEARTBEAT, hb.pack())


class FakeBoardB:
    """In-process Board B (gas ADC + MCP9808 + 4x VL53L1X ToF) firmware stand-in."""

    def __init__(
        self,
        transport: Transport,
        *,
        mcu_clock_offset_us: int = 80_000_000,
        adc_mv: tuple[int, int, int, int] = (550, 480, 520, 1205),
        temp_centi_c: int = 2350,
        tof_range_mm: tuple[int, int, int, int] = (274, 276, 950, 980),
        tof_status: tuple[int, int, int, int] = (0, 0, 0, 0),
        sensor_flags: int = 0,
    ) -> None:
        self.tx = transport
        self.parser = FrameParser()
        self.mcu_clock_offset_us = mcu_clock_offset_us
        self.adc_mv = list(adc_mv)
        self.temp_centi_c = temp_centi_c
        self.tof_range_mm = list(tof_range_mm)
        self.tof_status = list(tof_status)
        self.sensor_flags = sensor_flags

        self._seq = 0
        self._boot_mono_s: float | None = None
        self._last_echo_us = 0
        self._last_sens_s = 0.0
        self._last_hb_s = 0.0

    def mcu_micros(self, now_s: float) -> int:
        if self._boot_mono_s is None:
            self._boot_mono_s = now_s
        return (int((now_s - self._boot_mono_s) * 1e6) + self.mcu_clock_offset_us) & 0xFFFFFFFF

    def _send(self, msg_type: int, payload: bytes) -> None:
        if not self.tx.is_open:
            return
        seq = self._seq & 0xFF
        self._seq = (self._seq + 1) & 0xFF
        self.tx.write(encode_frame(msg_type, seq, payload))

    def step(self, now_s: float) -> None:
        if self._boot_mono_s is None:
            self._boot_mono_s = now_s

        chunk = self.tx.read(1024)
        if chunk:
            for frame in self.parser.feed(chunk):
                if frame.msg_type == MSG_HEARTBEAT:
                    hb = HeartbeatMsg.unpack(frame.payload)
                    self._last_echo_us = hb.sender_micros
                    reply = HeartbeatMsg(
                        version=PROTO_VERSION,
                        node_id=NODE_BOARD_B_SENSE,
                        sender_micros=self.mcu_micros(now_s),
                        echo_micros=self._last_echo_us,
                    )
                    self._send(MSG_HEARTBEAT, reply.pack())
                    self._last_hb_s = now_s

        # 20 Hz SENSORS
        if (now_s - self._last_sens_s) >= 0.050 - 1e-6:
            self._last_sens_s = now_s
            adc_raw = tuple(min(4095, max(0, int(round(mv * 4095.0 / 3300.0)))) for mv in self.adc_mv)
            sens = SensorsMsg(
                mcu_micros=self.mcu_micros(now_s),
                adc_raw=(adc_raw[0], adc_raw[1], adc_raw[2], adc_raw[3]),
                adc_mv=(self.adc_mv[0], self.adc_mv[1], self.adc_mv[2], self.adc_mv[3]),
                temp_centi_c=self.temp_centi_c,
                tof_range_mm=(
                    self.tof_range_mm[0],
                    self.tof_range_mm[1],
                    self.tof_range_mm[2],
                    self.tof_range_mm[3],
                ),
                tof_status=(
                    self.tof_status[0],
                    self.tof_status[1],
                    self.tof_status[2],
                    self.tof_status[3],
                ),
                sensor_flags=self.sensor_flags,
            )
            self._send(MSG_SENSORS, sens.pack())

        if (now_s - self._last_hb_s) >= 0.100 - 1e-6:
            self._last_hb_s = now_s
            hb = HeartbeatMsg(
                version=PROTO_VERSION,
                node_id=NODE_BOARD_B_SENSE,
                sender_micros=self.mcu_micros(now_s),
                echo_micros=self._last_echo_us,
            )
            self._send(MSG_HEARTBEAT, hb.pack())


def _find_workspace_dir() -> Path:
    env_ws = os.environ.get("ROVER_WS", "").strip()
    if env_ws and (Path(env_ws) / "config" / "rover.yaml").is_file():
        return Path(env_ws).resolve()
    for cand in [Path.cwd(), *Path(__file__).resolve().parents]:
        if (cand / "config" / "rover.yaml").is_file():
            return cand.resolve()
    return Path.cwd()


def main(args=None) -> int:
    parser = argparse.ArgumentParser(
        description="Run fake ESP32-S3 Board A + Board B over PTYs (optionally launching the full laptop hw driver stack)."
    )
    parser.add_argument(
        "--demo",
        action="store_true",
        help="Launch hw.launch.py (base_driver + gas_adapter + robot_state_publisher + EKF + odom_diagnostics) against the PTYs, arm after 3.5 s gyro bias, drive a short test profile, and print telemetry.",
    )
    parser.add_argument(
        "--duration-s",
        type=float,
        default=8.0,
        help="Duration in seconds when running --demo (0 = run until Ctrl-C).",
    )
    parsed = parser.parse_args(args=args)

    pty_a = PtyTransport.create_endpoint()
    pty_b = PtyTransport.create_endpoint()
    board_a = FakeBoardA(pty_a)
    board_b = FakeBoardB(pty_b)

    print(f"FAKE_MCU_READY motion_port={pty_a.slave_path} sense_port={pty_b.slave_path}", flush=True)

    launch_proc: subprocess.Popen | None = None
    ws_dir = _find_workspace_dir()

    if parsed.demo:
        cmd = [
            "ros2",
            "launch",
            "rover_hw_bringup",
            "hw.launch.py",
            f"motion_port:={pty_a.slave_path}",
            f"sense_port:={pty_b.slave_path}",
            "lidar:=false",
            "camera:=false",
            "nav:=false",
            "explore:=false",
            "gas:=true",
            "gas_prewarmed:=true",
            "rviz:=false",
            f"workspace_dir:={ws_dir}",
        ]
        launch_proc = subprocess.Popen(cmd, start_new_session=True)

    stop_flag = False

    def _on_sig(_signum, _frame):
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    demo_node = None
    arm_client = None
    cmd_pub = None
    demo_stats: dict[str, int] = {"odom": 0, "ekf": 0, "imu": 0, "tof": 0, "gas": 0}
    armed_sent = False

    if parsed.demo:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu, Range
        from std_msgs.msg import String
        from std_srvs.srv import SetBool

        rclpy.init()
        demo_node = rclpy.create_node("fake_mcu_demo_monitor")
        cmd_pub = demo_node.create_publisher(Twist, "/cmd_vel_nav", 10)
        arm_client = demo_node.create_client(SetBool, "/arm")
        demo_node.create_subscription(Odometry, "/odom", lambda _m: demo_stats.__setitem__("odom", demo_stats["odom"] + 1), 10)
        demo_node.create_subscription(Odometry, "/odometry/filtered", lambda _m: demo_stats.__setitem__("ekf", demo_stats["ekf"] + 1), 10)
        demo_node.create_subscription(Imu, "/imu/data", lambda _m: demo_stats.__setitem__("imu", demo_stats["imu"] + 1), 10)
        demo_node.create_subscription(Range, "/tof/cliff_left", lambda _m: demo_stats.__setitem__("tof", demo_stats["tof"] + 1), qos_profile_sensor_data)
        demo_node.create_subscription(String, "/gas/flags", lambda _m: demo_stats.__setitem__("gas", demo_stats["gas"] + 1), 10)

    t0 = time.monotonic()
    prev = t0
    arm_future = None
    arm_ok = False

    try:
        while not stop_flag:
            now = time.monotonic()
            dt = now - prev
            prev = now
            board_a.step(now, dt)
            board_b.step(now)

            if demo_node is not None:
                import rclpy
                from geometry_msgs.msg import Twist
                from std_srvs.srv import SetBool

                rclpy.spin_once(demo_node, timeout_sec=0.0)
                elapsed = now - t0
                if elapsed >= 4.2 and not armed_sent and arm_client.service_is_ready():
                    req = SetBool.Request()
                    req.data = True
                    arm_future = arm_client.call_async(req)
                    armed_sent = True
                if arm_future is not None and arm_future.done():
                    res = arm_future.result()
                    arm_ok = bool(res and res.success)
                    print(f"DEMO_ARM success={arm_ok} message={res.message if res else 'none'}", flush=True)
                    arm_future = None
                if arm_ok and elapsed < max(parsed.duration_s - 0.8, 5.0):
                    tw = Twist()
                    tw.linear.x = 0.20
                    tw.angular.z = 0.25
                    cmd_pub.publish(tw)

            if parsed.demo and parsed.duration_s > 0.0 and (now - t0) >= parsed.duration_s:
                break
            time.sleep(0.004)
    finally:
        if demo_node is not None:
            import rclpy

            demo_node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        if launch_proc is not None and launch_proc.poll() is None:
            try:
                pgid = os.getpgid(launch_proc.pid)
                os.killpg(pgid, signal.SIGINT)
                launch_proc.wait(timeout=5.0)
            except Exception:
                try:
                    os.killpg(os.getpgid(launch_proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        pty_a.close()
        pty_b.close()

    if parsed.demo:
        print(
            f"FAKE_MCU_DEMO_SUMMARY arm_ok={arm_ok} odom={demo_stats['odom']} ekf={demo_stats['ekf']} "
            f"imu={demo_stats['imu']} tof={demo_stats['tof']} gas={demo_stats['gas']} "
            f"enc_l={board_a.enc_left} enc_r={board_a.enc_right}",
            flush=True,
        )
        return 0 if (arm_ok and demo_stats["odom"] > 20 and demo_stats["ekf"] > 10 and demo_stats["gas"] > 5) else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
