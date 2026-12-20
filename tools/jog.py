#!/usr/bin/env python3
"""Low-speed, bounded-time bench motor jog tool (tracks MUST be suspended off the ground).

This script is strictly a fixed-duration bench actuator verification utility, NOT an interactive driving
interface. It clamps linear speed to <= 0.08 m/s and angular speed to <= 0.25 rad/s, requires
--wheels-off-ground, maintains a 20 Hz keepalive stream for the requested duration (<= 5.0 s),
and sends zero velocity plus disarm on exit or Ctrl-C.
"""

from __future__ import annotations

import argparse
import sys
import time


MAX_JOG_LINEAR_MPS = 0.08
MAX_JOG_ANGULAR_RADPS = 0.25
MAX_JOG_DURATION_S = 5.0


def main() -> int:
    parser = argparse.ArgumentParser(description="Bounded low-speed bench jog with automatic disarm.")
    parser.add_argument("--wheels-off-ground", action="store_true", required=True, help="Mandatory safety confirmation.")
    parser.add_argument("--vx", type=float, default=0.05, help="Linear speed [m/s], clamped to [-0.08, +0.08].")
    parser.add_argument("--wz", type=float, default=0.0, help="Angular speed [rad/s], clamped to [-0.25, +0.25].")
    parser.add_argument("--duration-s", type=float, default=1.5, help="Jog duration [s], clamped to <= 5.0 s.")
    args = parser.parse_args()

    if not args.wheels_off_ground:
        print("ERROR: tracks must be off the ground (--wheels-off-ground).", file=sys.stderr)
        return 2

    vx = max(-MAX_JOG_LINEAR_MPS, min(MAX_JOG_LINEAR_MPS, float(args.vx)))
    wz = max(-MAX_JOG_ANGULAR_RADPS, min(MAX_JOG_ANGULAR_RADPS, float(args.wz)))
    dur = max(0.1, min(MAX_JOG_DURATION_S, float(args.duration_s)))

    import rclpy
    from geometry_msgs.msg import Twist
    from std_srvs.srv import SetBool

    rclpy.init()
    node = rclpy.create_node("rover_bench_jog")
    pub = node.create_publisher(Twist, "/cmd_vel_nav", 10)
    arm_cli = node.create_client(SetBool, "/arm")

    if not arm_cli.wait_for_service(timeout_sec=3.0):
        print("ERROR: /arm service not available (is base_driver running?).", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    def _set_arm(state: bool) -> tuple[bool, str]:
        req = SetBool.Request()
        req.data = state
        fut = arm_cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=2.5)
        res = fut.result()
        if res is None:
            return False, "timeout"
        return bool(res.success), str(res.message)

    ok, msg = _set_arm(True)
    if not ok:
        print(f"ERROR: arm refused: {msg}", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    print(f"JOG_START vx={vx:.3f} m/s wz={wz:.3f} rad/s duration={dur:.2f} s (20 Hz deadman keepalive)")
    tw = Twist()
    tw.linear.x = vx
    tw.angular.z = wz
    t_end = time.monotonic() + dur
    try:
        while time.monotonic() < t_end:
            pub.publish(tw)
            rclpy.spin_once(node, timeout_sec=0.01)
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nInterrupted — stopping and disarming immediately.")
    finally:
        pub.publish(Twist())
        time.sleep(0.05)
        pub.publish(Twist())
        _set_arm(False)
        node.destroy_node()
        rclpy.shutdown()

    print("JOG_DONE disarmed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
