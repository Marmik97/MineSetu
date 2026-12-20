#!/usr/bin/env python3
"""Spin-in-place calibration tool to measure effective skid-steer track separation.

Spins the rover in place on the target floor surface (or observes an externally driven spin),
integrates bias-corrected BNO085 gyro yaw (/imu/data) against raw encoder differential distance
(/hw/enc_raw), and outputs `effective_track_separation_m` = (ds_right - ds_left) / delta_yaw_gyro.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time

import yaml


def main() -> int:
    parser = argparse.ArgumentParser(description="Calibrate effective_track_separation_m via in-place spin.")
    parser.add_argument("--config", default="config/hw/driver_hw.yaml", help="Path to driver_hw.yaml.")
    parser.add_argument("--angular-vel", type=float, default=0.35, help="In-place spin rate [rad/s].")
    parser.add_argument("--duration-s", type=float, default=6.0, help="Spin duration [s].")
    parser.add_argument("--observe-only", action="store_true", help="Do not arm or command motion; only record spin.")
    args = parser.parse_args()

    cfg_path = Path(args.config)
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))["base_driver"]["kinematics"]
    wheel_r = float(cfg["wheel_radius_m"])
    cpr = float(cfg["counts_per_wheel_rev"])
    sign_l = int(cfg.get("left_encoder_sign", 1))
    sign_r = int(cfg.get("right_encoder_sign", 1))
    mpt = (2.0 * math.pi * wheel_r) / cpr

    import rclpy
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    rclpy.init()
    node = rclpy.create_node("calibrate_spin")

    gyro_yaw = 0.0
    last_imu_t: float | None = None
    enc_state: dict[str, int] = {}

    def _on_imu(msg: Imu) -> None:
        nonlocal gyro_yaw, last_imu_t
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if last_imu_t is not None:
            dt = t - last_imu_t
            if 0.0 < dt < 0.2:
                gyro_yaw += float(msg.angular_velocity.z) * dt
        last_imu_t = t

    def _on_enc(msg: String) -> None:
        d = json.loads(msg.data)
        enc_state["l"] = int(d["enc_left"])
        enc_state["r"] = int(d["enc_right"])

    node.create_subscription(Imu, "/imu/data", _on_imu, 50)
    node.create_subscription(String, "/hw/enc_raw", _on_enc, 20)
    cmd_pub = node.create_publisher(Twist, "/cmd_vel_nav", 10)
    arm_cli = node.create_client(SetBool, "/arm")

    t_wait = time.monotonic() + 3.0
    while time.monotonic() < t_wait and ("l" not in enc_state or last_imu_t is None):
        rclpy.spin_once(node, timeout_sec=0.05)

    if "l" not in enc_state or last_imu_t is None:
        print("ERROR: Missing /imu/data or /hw/enc_raw.", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    if not args.observe_only:
        if not arm_cli.wait_for_service(timeout_sec=2.0):
            print("ERROR: /arm service unavailable.", file=sys.stderr)
            node.destroy_node()
            rclpy.shutdown()
            return 1
        req = SetBool.Request()
        req.data = True
        fut = arm_cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=2.5)
        if not fut.result() or not fut.result().success:
            print(f"ERROR: arm failed: {fut.result().message if fut.result() else 'timeout'}", file=sys.stderr)
            node.destroy_node()
            rclpy.shutdown()
            return 1

    l0, r0 = enc_state["l"], enc_state["r"]
    gyro_yaw = 0.0
    tw = Twist()
    tw.angular.z = float(args.angular_vel)
    t_end = time.monotonic() + max(0.5, float(args.duration_s))

    try:
        while time.monotonic() < t_end:
            if not args.observe_only:
                cmd_pub.publish(tw)
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.03)
    finally:
        if not args.observe_only:
            cmd_pub.publish(Twist())
            t_settle = time.monotonic() + 0.5
            while time.monotonic() < t_settle:
                rclpy.spin_once(node, timeout_sec=0.05)
            dis = SetBool.Request()
            dis.data = False
            fut_d = arm_cli.call_async(dis)
            rclpy.spin_until_future_complete(node, fut_d, timeout_sec=2.0)

    ds_l = sign_l * (enc_state["l"] - l0) * mpt
    ds_r = sign_r * (enc_state["r"] - r0) * mpt
    diff_arc_m = ds_r - ds_l

    if abs(gyro_yaw) < 0.25:
        print(f"ERROR: Insufficient rotation measured by gyro ({gyro_yaw:.3f} rad).", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    b_eff = abs(diff_arc_m / gyro_yaw)
    b_geom = 0.4907
    slip_overread = b_eff / b_geom

    print(f"Gyro integrated yaw: {gyro_yaw:.4f} rad ({math.degrees(gyro_yaw):.1f} deg)")
    print(f"Track arc delta (ds_r - ds_l): {diff_arc_m:.4f} m")
    print(f"Effective track separation: {b_eff:.4f} m (slip yaw over-read ratio vs {b_geom} m CAD = {slip_overread:.3f}x)")
    print("\n# Paste into config/hw/driver_hw.yaml under base_driver.kinematics:")
    print(f"    effective_track_separation_m: {b_eff:.4f}")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
