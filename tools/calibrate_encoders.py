#!/usr/bin/env python3
"""Interactive encoder counts-per-revolution calibration tool.

With motors DISARMED and tracks lifted off the ground, mark a drive sprocket tooth, rotate that
sprocket forward by N exact turns by hand (if worm gear prevents back-driving, use tools/jog.py
while counting exact sprocket revolutions on video/tachometer), and press Enter to compute
`counts_per_wheel_rev` and encoder sign for config/hw/driver_hw.yaml.
"""

from __future__ import annotations

import argparse
import json
import sys
import time


def main() -> int:
    parser = argparse.ArgumentParser(description="Compute counts_per_wheel_rev from N measured sprocket turns.")
    parser.add_argument("--side", choices=("left", "right", "both"), default="both")
    parser.add_argument("--turns", type=float, default=5.0, help="Exact number of forward sprocket revolutions.")
    parser.add_argument(
        "--non-interactive-window-s",
        type=float,
        default=0.0,
        help="If > 0, measure over a fixed time window instead of waiting for Enter.",
    )
    args = parser.parse_args()
    if args.turns <= 0.0:
        print("ERROR: --turns must be positive.", file=sys.stderr)
        return 2

    import rclpy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("calibrate_encoders")
    latest: dict[str, int] = {}

    def _on_enc(msg: String) -> None:
        data = json.loads(msg.data)
        latest["enc_left"] = int(data["enc_left"])
        latest["enc_right"] = int(data["enc_right"])

    node.create_subscription(String, "/hw/enc_raw", _on_enc, 10)

    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline and "enc_left" not in latest:
        rclpy.spin_once(node, timeout_sec=0.05)

    if "enc_left" not in latest:
        print("ERROR: No messages on /hw/enc_raw (start base_driver first).", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    start_l, start_r = latest["enc_left"], latest["enc_right"]
    print(f"Initial counts: left={start_l}, right={start_r}")

    if args.non_interactive_window_s > 0.0:
        t_end = time.monotonic() + args.non_interactive_window_s
        while time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)
    else:
        input(f"Rotate {args.side} sprocket forward {args.turns:.2f} turns, then press Enter...")
        t_flush = time.monotonic() + 0.3
        while time.monotonic() < t_flush:
            rclpy.spin_once(node, timeout_sec=0.05)

    end_l, end_r = latest["enc_left"], latest["enc_right"]
    dl = end_l - start_l
    dr = end_r - start_r

    print(f"Measured deltas over {args.turns:.3f} turns: d_left={dl}, d_right={dr}")
    cpr_l = abs(dl) / args.turns
    cpr_r = abs(dr) / args.turns
    sign_l = 1 if dl >= 0 else -1
    sign_r = 1 if dr >= 0 else -1

    if args.side == "left":
        cpr_mean = cpr_l
    elif args.side == "right":
        cpr_mean = cpr_r
    else:
        cpr_mean = 0.5 * (cpr_l + cpr_r)

    print("\n# Paste into config/hw/driver_hw.yaml under base_driver.kinematics:")
    print(f"    counts_per_wheel_rev: {cpr_mean:.1f}")
    print(f"    left_encoder_sign: {sign_l}")
    print(f"    right_encoder_sign: {sign_r}")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
