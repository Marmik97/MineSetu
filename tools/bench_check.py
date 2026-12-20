#!/usr/bin/env python3
"""Hardware bench verification tool (run with rover on stand, tracks/wheels off the ground).

Checks:
  1. Serial port device nodes (/dev/rover_motion, /dev/rover_sense, /dev/ttyUSB0) if --check-ports is active.
  2. Board A + Board B link heartbeats and clock-offset metrics (/hw/link_metrics).
  3. Message rates on /odom (~50 Hz), /imu/data (~50 Hz), /tof/* (~20 Hz), and /gas/flags.
  4. Startup 3 s gyro-bias completion (/imu/bias_ready).
  5. ToF range sanity (finite >= 0.04 m or +inf) and gas/temperature reading sanity.
  6. Optional encoder sign check (--check-encoder-sign --wheels-off-ground): briefly pulses each side at
     0.05 m/s for 0.6 s while tracks are suspended in the air and verifies positive count increment.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import sys
import time
from typing import Any


def main() -> int:
    parser = argparse.ArgumentParser(description="Bench check for rover hardware driver, sensors, and encoder signs.")
    parser.add_argument("--motion-port", default="/dev/rover_motion")
    parser.add_argument("--sense-port", default="/dev/rover_sense")
    parser.add_argument("--lidar-port", default="/dev/ttyUSB0")
    parser.add_argument("--skip-port-files", action="store_true", help="Skip filesystem check on /dev/* (useful with PTYs).")
    parser.add_argument("--window-s", type=float, default=4.0, help="Rate measurement window [s].")
    parser.add_argument("--check-encoder-sign", action="store_true", help="Pulse tracks briefly to verify encoder polarity.")
    parser.add_argument("--wheels-off-ground", action="store_true", help="Confirm tracks are suspended clear of the floor.")
    args = parser.parse_args()

    failures: list[str] = []

    if not args.skip_port_files:
        for label, p_str in (("motion", args.motion_port), ("sense", args.sense_port), ("lidar", args.lidar_port)):
            p = Path(p_str)
            exists = p.exists()
            readable = os.access(p_str, os.R_OK | os.W_OK) if exists else False
            print(f"[PORT] {label:8s} path={p_str:20s} exists={exists} rw={readable}")
            if label in ("motion", "sense") and not exists:
                failures.append(f"missing_port:{p_str}")

    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import BatteryState, Imu, Range, Temperature
    from std_msgs.msg import Bool, String
    from std_srvs.srv import SetBool

    rclpy.init()
    node = rclpy.create_node("rover_bench_check")

    counts = {
        "odom": 0,
        "imu": 0,
        "cliff_l": 0,
        "cliff_r": 0,
        "fwd_l": 0,
        "fwd_r": 0,
        "temp": 0,
        "gas_flags": 0,
    }
    latest: dict[str, Any] = {
        "link": None,
        "bias_ready": False,
        "enc": None,
        "temp_c": None,
        "battery_v": None,
        "tof": {},
        "gas": None,
    }

    latched_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Odometry, "/odom", lambda _m: counts.__setitem__("odom", counts["odom"] + 1), 20)
    node.create_subscription(Imu, "/imu/data", lambda _m: counts.__setitem__("imu", counts["imu"] + 1), 20)
    node.create_subscription(Bool, "/imu/bias_ready", lambda m: latest.__setitem__("bias_ready", bool(m.data)), latched_qos)
    node.create_subscription(BatteryState, "/battery", lambda m: latest.__setitem__("battery_v", float(m.voltage)), 10)
    node.create_subscription(String, "/hw/link_metrics", lambda m: latest.__setitem__("link", json.loads(m.data)), 10)
    node.create_subscription(String, "/hw/enc_raw", lambda m: latest.__setitem__("enc", json.loads(m.data)), 10)
    node.create_subscription(
        Temperature,
        "/gas/temp",
        lambda m: (counts.__setitem__("temp", counts["temp"] + 1), latest.__setitem__("temp_c", float(m.temperature))),
        10,
    )
    node.create_subscription(
        String,
        "/gas/flags",
        lambda m: (counts.__setitem__("gas_flags", counts["gas_flags"] + 1), latest.__setitem__("gas", json.loads(m.data))),
        10,
    )

    for key, topic in (
        ("cliff_l", "/tof/cliff_left"),
        ("cliff_r", "/tof/cliff_right"),
        ("fwd_l", "/tof/fwd_left"),
        ("fwd_r", "/tof/fwd_right"),
    ):
        def _mk_tof_cb(k: str):
            def _cb(msg: Range) -> None:
                counts[k] += 1
                latest["tof"][k] = float(msg.range)
            return _cb
        node.create_subscription(Range, topic, _mk_tof_cb(key), qos_profile_sensor_data)

    # Settle discovery
    t_settle = time.monotonic() + 1.5
    while time.monotonic() < t_settle:
        rclpy.spin_once(node, timeout_sec=0.05)

    for k in counts:
        counts[k] = 0

    t0 = time.monotonic()
    while (time.monotonic() - t0) < args.window_s:
        rclpy.spin_once(node, timeout_sec=0.02)
    elapsed = max(time.monotonic() - t0, 1e-3)

    odom_hz = counts["odom"] / elapsed
    imu_hz = counts["imu"] / elapsed
    print(f"[RATE] /odom={odom_hz:.1f} Hz  /imu/data={imu_hz:.1f} Hz  bias_ready={latest['bias_ready']}")
    for k in ("cliff_l", "cliff_r", "fwd_l", "fwd_r"):
        hz = counts[k] / elapsed
        val = latest["tof"].get(k)
        print(f"[TOF ] {k:8s} rate={hz:5.1f} Hz  range_m={val}")
        if hz < 10.0:
            failures.append(f"low_tof_rate:{k}:{hz:.1f}Hz")
        if val is not None and not (math.isinf(val) or (0.03 <= val <= 2.0)):
            failures.append(f"invalid_tof_range:{k}:{val}")

    if odom_hz < 30.0:
        failures.append(f"low_odom_rate:{odom_hz:.1f}Hz")
    if imu_hz < 30.0:
        failures.append(f"low_imu_rate:{imu_hz:.1f}Hz")
    if not latest["bias_ready"]:
        failures.append("gyro_bias_not_ready")

    link = latest["link"] or {}
    print(f"[LINK] {json.dumps(link, sort_keys=True)}")
    if not link.get("motion_link_alive", False):
        failures.append("motion_link_offline")
    if not link.get("sense_link_alive", False):
        failures.append("sense_link_offline")

    temp_c = latest["temp_c"]
    print(f"[ENV ] temp_c={temp_c}  battery_v={latest['battery_v']}  gas_msgs={counts['gas_flags']}")
    if temp_c is None or not (-10.0 <= temp_c <= 75.0):
        failures.append(f"temp_out_of_range:{temp_c}")
    if counts["gas_flags"] == 0:
        failures.append("missing_gas_flags")

    if args.check_encoder_sign:
        if not args.wheels_off_ground:
            print("[ENC ] Refusing --check-encoder-sign without --wheels-off-ground.", file=sys.stderr)
            failures.append("wheels_off_ground_not_confirmed")
        else:
            arm_cli = node.create_client(SetBool, "/arm")
            cmd_pub = node.create_publisher(Twist, "/cmd_vel_nav", 10)
            if not arm_cli.wait_for_service(timeout_sec=2.0):
                failures.append("arm_service_unavailable")
            else:
                req = SetBool.Request()
                req.data = True
                fut = arm_cli.call_async(req)
                rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
                if not fut.result() or not fut.result().success:
                    failures.append("arm_failed_for_encoder_check")
                else:
                    enc0 = dict(latest["enc"] or {"enc_left": 0, "enc_right": 0})
                    t_pulse = time.monotonic() + 0.6
                    tw = Twist()
                    tw.linear.x = 0.05
                    while time.monotonic() < t_pulse:
                        cmd_pub.publish(tw)
                        rclpy.spin_once(node, timeout_sec=0.05)
                    cmd_pub.publish(Twist())
                    t_stop = time.monotonic() + 0.3
                    while time.monotonic() < t_stop:
                        rclpy.spin_once(node, timeout_sec=0.05)
                    enc1 = dict(latest["enc"] or enc0)
                    dl = int(enc1["enc_left"]) - int(enc0["enc_left"])
                    dr = int(enc1["enc_right"]) - int(enc0["enc_right"])
                    print(f"[ENC ] forward pulse delta: d_left={dl} ticks, d_right={dr} ticks")
                    if dl <= 0:
                        failures.append(f"left_encoder_non_positive:{dl}")
                    if dr <= 0:
                        failures.append(f"right_encoder_non_positive:{dr}")
                    dis_req = SetBool.Request()
                    dis_req.data = False
                    fut_d = arm_cli.call_async(dis_req)
                    rclpy.spin_until_future_complete(node, fut_d, timeout_sec=2.0)

    node.destroy_node()
    rclpy.shutdown()

    if failures:
        print(f"BENCH_CHECK FAIL ({len(failures)}): {', '.join(failures)}")
        return 1
    print("BENCH_CHECK PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
