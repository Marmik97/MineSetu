#!/usr/bin/env python3
"""Typed velocity command relay: /cmd_vel_in -> /cmd_vel (pass-through until safety supervisor)."""

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node


class CmdVelRelayNode(Node):
    """Forwards /cmd_vel_in (Twist) to /cmd_vel (Twist)."""

    def __init__(self) -> None:
        super().__init__("cmd_vel_relay")
        self._pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._sub = self.create_subscription(Twist, "/cmd_vel_in", self._on_cmd, 10)

    def _on_cmd(self, msg: Twist) -> None:
        self._pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelRelayNode()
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
