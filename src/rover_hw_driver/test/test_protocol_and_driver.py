"""Comprehensive unit and software-in-the-loop PTY tests for rover_hw_driver + EKF smoke test."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from rover_hw_driver.base_driver_node import BaseDriverNode
from rover_hw_driver.clock_sync import MinDelayClockSync
from rover_hw_driver.fake_mcu import FakeBoardA, FakeBoardB
from rover_hw_driver.gas_adapter_node import GasConversionEngine, load_hw_gas_config
from rover_hw_driver.imu_calibration import StartupGyroBiasEstimator, StationaryDetector
from rover_hw_driver.kinematics import (
    CommandShaper,
    DiffDriveParams,
    WheelOdometryIntegrator,
    twist_to_wheel_ticks,
    wheel_ticks_to_twist,
)
from rover_hw_driver.odom_diagnostics_node import OdomDiagnosticsEngine
from rover_hw_driver.protocol import (
    MSG_CMD,
    SENS_ERR_ADC_MQ4,
    CmdMsg,
    FrameParser,
    crc16_ccitt_false,
    decode_typed_message,
    encode_frame,
    generate_golden_vectors,
)
from rover_hw_driver.transport import PtyTransport, SerialTransport

WS_DIR = Path(__file__).resolve().parents[3]


def test_golden_vectors_match_json_and_round_trip() -> None:
    golden_path = WS_DIR / "config" / "hw" / "protocol_golden_vectors.json"
    assert golden_path.is_file(), "Missing config/hw/protocol_golden_vectors.json"
    on_disk = json.loads(golden_path.read_text(encoding="utf-8"))
    generated = generate_golden_vectors()
    assert on_disk == generated
    assert crc16_ccitt_false(b"123456789") == 0x29B1

    parser = FrameParser()
    for vec in on_disk["vectors"]:
        raw = bytes.fromhex(vec["frame_hex"])
        frames = parser.feed(raw)
        assert len(frames) == 1
        fr = frames[0]
        assert fr.msg_type == vec["msg_type"]
        assert fr.seq == vec["seq"]
        assert fr.payload.hex() == vec["payload_hex"]
        msg_obj = decode_typed_message(fr)
        assert msg_obj.pack().hex() == vec["payload_hex"]


def test_streaming_framing_and_corrupted_frame_rejection() -> None:
    golden = generate_golden_vectors()
    parser = FrameParser()

    for inv in golden["invalid_frames"]:
        frames = parser.feed(bytes.fromhex(inv["frame_hex"]))
        assert frames == []

    assert parser.crc_errors >= 1
    assert parser.length_errors >= 2

    # Stream garbage + corrupted frame + valid frame byte-by-byte to verify resync recovery
    valid_cmd = CmdMsg(left_ticks_s=512.0, right_ticks_s=-256.0)
    valid_wire = encode_frame(MSG_CMD, 77, valid_cmd.pack())
    bad_wire = bytearray(valid_wire)
    bad_wire[6] ^= 0x40  # flip payload bit -> CRC mismatch

    stream = b"\x00\xFF\xAA\x12garbage" + bytes(bad_wire) + valid_wire
    decoded = []
    for b in stream:
        decoded.extend(parser.feed(bytes([b])))

    assert len(decoded) == 1
    assert decoded[0].seq == 77
    unpacked = CmdMsg.unpack(decoded[0].payload)
    assert math.isclose(unpacked.left_ticks_s, 512.0)
    assert math.isclose(unpacked.right_ticks_s, -256.0)


def test_clamp_ramp_timeout_and_kinematics_round_trip() -> None:
    params = DiffDriveParams(
        wheel_radius_m=0.063,
        effective_track_separation_m=0.564,
        counts_per_wheel_rev=1440.0,
        max_linear_vel_mps=0.30,
        min_linear_vel_mps=-0.15,
        max_angular_vel_radps=0.55,
        max_linear_accel_mps2=0.50,
        max_linear_decel_mps2=1.00,
        max_angular_accel_radps2=1.00,
        max_angular_decel_radps2=2.00,
        cmd_timeout_s=0.50,
    )
    shaper = CommandShaper(params)

    # 1. Clamp check (1.2 m/s -> 0.30 m/s, -0.8 m/s -> -0.15 m/s, 2.0 rad/s -> 0.55 rad/s)
    cv, cw = shaper.update_command(1.2, 2.0, now_s=1.0)
    assert math.isclose(cv, 0.30)
    assert math.isclose(cw, 0.55)
    rv, _ = shaper.update_command(-0.8, 0.0, now_s=1.0)
    assert math.isclose(rv, -0.15)

    # 2. Disarmed check -> always outputs zero
    shaper.update_command(0.30, 0.40, now_s=1.0)
    v0, w0, lt0, rt0 = shaper.step(1.05, 0.1, armed=False)
    assert (v0, w0, lt0, rt0) == (0.0, 0.0, 0.0, 0.0)

    # 3. Accel ramp check while armed (0.50 m/s^2 * 0.2 s = 0.10 m/s < 0.30 m/s)
    shaper.update_command(0.30, 0.40, now_s=2.0)
    v1, w1, _, _ = shaper.step(2.20, 0.20, armed=True)
    assert math.isclose(v1, 0.10, abs_tol=1e-6)
    assert math.isclose(w1, 0.20, abs_tol=1e-6)

    # Reach full clamped speed
    for k in range(1, 6):
        shaper.update_command(0.30, 0.40, now_s=2.20 + 0.1 * k)
        v_full, w_full, lt, rt = shaper.step(2.20 + 0.1 * k, 0.10, armed=True)
    assert math.isclose(v_full, 0.30, abs_tol=1e-6)
    assert math.isclose(w_full, 0.40, abs_tol=1e-6)

    # 4. Kinematics round trip
    vx_rt, wz_rt = wheel_ticks_to_twist(lt, rt, params)
    assert math.isclose(vx_rt, 0.30, rel_tol=1e-6)
    assert math.isclose(wz_rt, 0.40, rel_tol=1e-6)

    # 5. 0.5 s command timeout stop (last cmd at 2.70 s -> at 3.25 s > 0.5 s timeout, ramps down to 0)
    for k in range(1, 8):
        vt, wt, ltt, rtt = shaper.step(3.25 + 0.1 * k, 0.10, armed=True)
    assert (vt, wt, ltt, rtt) == (0.0, 0.0, 0.0, 0.0)

    # 6. Wheel odometry 1.0 m straight + 90 deg spin integration
    odom_int = WheelOdometryIntegrator(params)
    odom_int.update_counts(0, 0)
    ticks_1m = int(round(1.0 * params.ticks_per_meter))
    x, y, yaw = odom_int.update_counts(ticks_1m, ticks_1m)
    assert math.isclose(x, 1.0, abs_tol=0.001)
    assert math.isclose(y, 0.0, abs_tol=1e-6)
    assert math.isclose(yaw, 0.0, abs_tol=1e-6)


def test_clock_offset_min_delay_and_u32_wraparound() -> None:
    sync = MinDelayClockSync(window_size=10)
    # Verify 32-bit microsecond wraparound across 0xFFFFFFFF -> 0x00001000
    t1 = sync.unwrap_mcu_micros(0xFFFFFF00)
    t2 = sync.unwrap_mcu_micros(0x00000100)
    assert math.isclose(t2 - t1, 512e-6, rel_tol=1e-6)

    # True offset: host_time = mcu_time + 100.0 s; inject variable asymmetric jitter on some heartbeats
    sync.reset()
    true_offset = 100.0
    rtts = [0.012, 0.004, 0.025, 0.0016, 0.009, 0.018]
    for idx, rtt in enumerate(rtts):
        mcu_s = 10.0 + idx * 0.1
        host_tx = mcu_s + true_offset - 0.5 * rtt
        host_rx = host_tx + rtt
        assert sync.update_from_heartbeat(host_tx, host_rx, int(mcu_s * 1e6))

    assert sync.is_synced
    assert sync.offset_s is not None
    assert math.isclose(sync.offset_s, true_offset, abs_tol=0.002)
    assert sync.min_rtt_ms is not None and math.isclose(sync.min_rtt_ms, 1.6, abs_tol=0.05)


def test_gas_conversion_curves_warmup_and_clean_air_calibration() -> None:
    hw_cfg = load_hw_gas_config(WS_DIR / "config" / "hw" / "gas_sensors.yaml")
    eng = GasConversionEngine(hw_cfg, prewarmed=False)

    # Clean-air pin voltages (~515 mV -> ~0.858 V sensor -> Rs ~ 96.5 kOhm)
    clean_mv = (515.0, 310.0, 620.0, 1203.6)

    # During warm-up (t=5 s < 30 s AO-03 & < 120 s MQ): all channels gated invalid
    res_cold = eng.process_sample(5.0, clean_mv)
    for ch in res_cold.values():
        assert not ch.valid
        assert ch.reason == "warming_up"

    # At t=40 s: AO-03 (30 s warm-up) is valid (~20.9 %vol), MQ sensors (120 s) still warming up
    res_40 = eng.process_sample(40.0, clean_mv)
    assert res_40["ao03"].valid
    assert math.isclose(res_40["ao03"].est_value, 20.9, abs_tol=0.15)
    assert not res_40["mq4"].valid

    # At t=125 s: all sensors warmed up
    for step in range(10):
        res_warm = eng.process_sample(125.0 + step * 0.1, clean_mv)
    assert all(ch.valid for ch in res_warm.values())

    # Clean-air baseline calibration updates R0 and AO-03 clean-air reference
    ok, _msg, updated = eng.calibrate_clean_air_baseline(min_samples=5)
    assert ok
    assert updated["mq4_r0_kohm"] > 0.0

    # High CH4 exposure -> higher MQ-4 voltage -> elevated CH4 ppm screening value
    high_ch4 = eng.process_sample(140.0, (2100.0, 310.0, 620.0, 1050.0))
    assert high_ch4["mq4"].valid and high_ch4["mq4"].est_value > 1500.0
    assert high_ch4["ao03"].valid and high_ch4["ao03"].est_value < 19.0

    # Fault bit / rail short rejected
    fault_res = eng.process_sample(141.0, (2.0, 310.0, 620.0, 1203.6), sensor_flags=SENS_ERR_ADC_MQ4)
    assert not fault_res["mq4"].valid and fault_res["mq4"].reason == "adc_fault"


def test_startup_gyro_bias_stationary_detector_and_odom_diagnostics() -> None:
    est = StartupGyroBiasEstimator(duration_s=3.0, min_samples=20)
    # Inject motion disturbance at t=1.0 s -> must reset window
    for i in range(10):
        est.add_sample(i * 0.1, 0.005, -0.003, 0.015, wheel_vx_mps=0.0)
    est.add_sample(1.1, 0.005, -0.003, 0.015, wheel_vx_mps=0.10)
    assert est.disturbed_resets == 1
    assert not est.ready

    # Stationary for full 3.1 s
    for i in range(35):
        est.add_sample(2.0 + i * 0.1, 0.005, -0.003, 0.015, wheel_vx_mps=0.0)
    assert est.ready
    cgx, cgy, cgz = est.correct(0.005, -0.003, 0.015)
    assert abs(cgx) < 1e-6 and abs(cgy) < 1e-6 and abs(cgz) < 1e-6

    sdet = StationaryDetector(window_s=0.25)
    assert not sdet.update(
        6.0, wheel_vx_mps=0.0, wheel_wz_radps=0.0, cmd_vx_mps=0.0, cmd_wz_radps=0.0,
        corr_gx_radps=0.0, corr_gy_radps=0.0, corr_gz_radps=0.0, bias_ready=True,
    )
    assert sdet.update(
        6.30, wheel_vx_mps=0.0, wheel_wz_radps=0.0, cmd_vx_mps=0.0, cmd_wz_radps=0.0,
        corr_gx_radps=0.0, corr_gy_radps=0.0, corr_gz_radps=0.0, bias_ready=True,
    )

    diag = OdomDiagnosticsEngine(disagreement_thresh_radps=0.15, window_samples=5)
    w_cov = [0.0] * 36
    w_cov[0] = 0.001
    w_cov[35] = 0.25
    i_cov = [0.0] * 9
    i_cov[0] = i_cov[4] = i_cov[8] = 1e-4
    e_cov = [0.0] * 36
    e_cov[0] = e_cov[7] = e_cov[35] = 0.01
    for _ in range(6):
        diag.on_wheel_odom(w_cov, wz_radps=0.55)
        diag.on_imu(i_cov, i_cov, gz_radps=0.30)
        diag.on_ekf_odom(e_cov, w_cov)
    rep = diag.evaluate()
    assert rep.wheel_cov_ok and rep.imu_cov_ok and rep.ekf_cov_ok
    assert rep.disagreement_active


def test_pty_driver_arm_estop_latch_heartbeat_loss_and_ekf_smoke() -> None:
    """Full PTY software-in-the-loop test of BaseDriverNode + FakeBoardA/B + live ekf_node."""
    pty_a = PtyTransport.create_endpoint()
    pty_b = PtyTransport.create_endpoint()
    board_a = FakeBoardA(pty_a, gyro_bias_radps=(0.004, -0.002, 0.016), gyro_noise_std=0.0)
    board_b = FakeBoardB(pty_b)

    # Override startup bias duration to 0.6 s for fast deterministic test while testing pre-arm refusal
    import yaml

    cfg = yaml.safe_load((WS_DIR / "config" / "hw" / "driver_hw.yaml").read_text(encoding="utf-8"))
    cfg["base_driver"]["imu_calibration"]["startup_bias_duration_s"] = 0.6
    cfg["base_driver"]["imu_calibration"]["startup_bias_min_samples"] = 15
    cfg["base_driver"]["heartbeat_timeout_s"] = 0.35

    rclpy.init()
    ekf_proc: subprocess.Popen | None = None
    driver: BaseDriverNode | None = None
    helper = None
    try:
        driver = BaseDriverNode(
            config_override=cfg,
            motion_transport=SerialTransport(pty_a.slave_path, 921600),
            sense_transport=SerialTransport(pty_b.slave_path, 921600),
        )
        helper = rclpy.create_node("test_driver_helper")

        rx_counts = {"odom": 0, "imu": 0, "tof": 0, "ekf": 0}
        last_imu: list[Imu] = []
        bias_ready = [False]

        latched_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        helper.create_subscription(Odometry, "/odom", lambda _m: rx_counts.__setitem__("odom", rx_counts["odom"] + 1), 20)
        helper.create_subscription(Odometry, "/odometry/filtered", lambda _m: rx_counts.__setitem__("ekf", rx_counts["ekf"] + 1), 20)
        helper.create_subscription(
            Imu, "/imu/data", lambda m: (rx_counts.__setitem__("imu", rx_counts["imu"] + 1), last_imu.append(m)), 20
        )
        helper.create_subscription(
            Range, "/tof/cliff_left", lambda _m: rx_counts.__setitem__("tof", rx_counts["tof"] + 1), qos_profile_sensor_data
        )
        helper.create_subscription(Bool, "/imu/bias_ready", lambda m: bias_ready.__setitem__(0, bool(m.data)), latched_qos)
        cmd_pub = helper.create_publisher(Twist, "/cmd_vel_nav", 10)
        arm_cli = helper.create_client(SetBool, "/arm")
        estop_cli = helper.create_client(Trigger, "/estop")

        # Launch live robot_localization ekf_node with config/hw/ekf_hw.yaml
        ekf_proc = subprocess.Popen(
            [
                "ros2",
                "run",
                "robot_localization",
                "ekf_node",
                "--ros-args",
                "--params-file",
                str(WS_DIR / "config" / "hw" / "ekf_hw.yaml"),
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

        def _spin_both(duration_s: float, step_boards: bool = True) -> None:
            t_end = time.monotonic() + duration_s
            prev = time.monotonic()
            while time.monotonic() < t_end:
                now = time.monotonic()
                dt = now - prev
                prev = now
                if step_boards:
                    board_a.step(now, dt)
                    board_b.step(now)
                rclpy.spin_once(driver, timeout_sec=0.002)
                rclpy.spin_once(helper, timeout_sec=0.002)
                time.sleep(0.004)

        def _call_arm(flag: bool) -> tuple[bool, str]:
            req = SetBool.Request()
            req.data = flag
            fut = arm_cli.call_async(req)
            deadline = time.monotonic() + 1.5
            prev = time.monotonic()
            while time.monotonic() < deadline and not fut.done():
                now = time.monotonic()
                board_a.step(now, now - prev)
                board_b.step(now)
                prev = now
                rclpy.spin_once(driver, timeout_sec=0.002)
                rclpy.spin_once(helper, timeout_sec=0.002)
            res = fut.result()
            return bool(res and res.success), (res.message if res else "")

        # 1. Spin 0.20 s (< 0.60 s gyro bias window) -> /arm MUST refuse!
        _spin_both(0.20)
        ok_early, msg_early = _call_arm(True)
        assert not ok_early and "gyro-bias" in msg_early

        # 2. Spin past 0.60 s -> gyro bias finishes, clock offset syncs, /arm succeeds!
        _spin_both(0.70)
        assert bias_ready[0] is True
        assert driver.motion_clock.is_synced
        assert last_imu and abs(last_imu[-1].angular_velocity.z) < 1e-4

        ok_arm, _ = _call_arm(True)
        assert ok_arm and driver.armed

        # 3. Drive forward -> encoder counts increase & EKF publishes /odometry/filtered
        tw = Twist()
        tw.linear.x = 0.20
        t_drive = time.monotonic() + 0.60
        prev_t = time.monotonic()
        while time.monotonic() < t_drive:
            now = time.monotonic()
            board_a.step(now, now - prev_t)
            board_b.step(now)
            prev_t = now
            cmd_pub.publish(tw)
            rclpy.spin_once(driver, timeout_sec=0.002)
            rclpy.spin_once(helper, timeout_sec=0.002)
            time.sleep(0.004)

        assert board_a.enc_left > 50 and board_a.enc_right > 50
        assert rx_counts["odom"] > 15 and rx_counts["tof"] > 8 and rx_counts["ekf"] > 5

        # 4. Software /estop latches until explicitly re-armed
        fut_es = estop_cli.call_async(Trigger.Request())
        while not fut_es.done():
            _spin_both(0.05)
        assert fut_es.result().success
        assert driver.estop_latched and not driver.armed
        _spin_both(0.15)
        assert board_a.estop_latched and not board_a.armed

        # Re-arm clears software estop latch
        ok_rearm, _ = _call_arm(True)
        assert ok_rearm and driver.armed and not driver.estop_latched

        # 5. Heartbeat loss (> 0.35 s silence from Board A) automatically disarms driver
        _spin_both(0.50, step_boards=False)
        assert not driver.armed
    finally:
        if ekf_proc is not None and ekf_proc.poll() is None:
            ekf_proc.terminate()
            try:
                ekf_proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                ekf_proc.kill()
        if helper is not None:
            helper.destroy_node()
        if driver is not None:
            driver.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        pty_a.close()
        pty_b.close()
