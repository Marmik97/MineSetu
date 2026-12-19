#!/usr/bin/env python3
"""DIAGNOSTIC ONLY: broadcast odom -> base_link TF from /ground_truth/pose when tf_source:=gt."""

import math

from geometry_msgs.msg import PoseStamped, TransformStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class OdomToTfNode(Node):
    """Diagnostic-only odom -> base_link TF broadcaster from /ground_truth/pose (off by default)."""

    def __init__(self) -> None:
        super().__init__("odom_to_tf")
        self.declare_parameter("tf_source", "gt")
        self._tf_source = self.get_parameter("tf_source").get_parameter_value().string_value.strip()
        if self._tf_source != "gt":
            raise ValueError(
                f"odom_to_tf.py is diagnostic-only (tf_source:='gt'); got {self._tf_source!r}. "
                "Use robot_localization ekf_node (tf_source:=ekf) for normal operation."
           )

        self._broadcaster = TransformBroadcaster(self)
        self._gt_origin: tuple[float, float, float] | None = None

        self.get_logger().warn(
            "======================================================================"
       )
        self.get_logger().warn(
            "DIAGNOSTIC ONLY: odom_to_tf is publishing odom->base_link from "
            "/ground_truth/pose! NEVER use tf_source:=gt in stack benchmarks."
       )
        self.get_logger().warn(
            "======================================================================"
       )
        self._sub = self.create_subscription(
            PoseStamped,
            "/ground_truth/pose",
            self._on_gt_pose,
            qos_profile_sensor_data,
       )

    def _on_gt_pose(self, msg: PoseStamped) -> None:
        px = msg.pose.position.x
        py = msg.pose.position.y
        q = msg.pose.orientation
        yaw = _yaw_from_quat(q.x, q.y, q.z, q.w)

        if self._gt_origin is None:
            self._gt_origin = (px, py, yaw)

        x0, y0, yaw0 = self._gt_origin
        dx = px - x0
        dy = py - y0
        c = math.cos(-yaw0)
        s = math.sin(-yaw0)
        rx = c * dx - s * dy
        ry = s * dx + c * dy
        ryaw = math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0))

        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_link"
        tf.transform.translation.x = rx
        tf.transform.translation.y = ry
        tf.transform.translation.z = msg.pose.position.z
        tf.transform.rotation.x = 0.0
        tf.transform.rotation.y = 0.0
        tf.transform.rotation.z = math.sin(ryaw / 2.0)
        tf.transform.rotation.w = math.cos(ryaw / 2.0)
        self._broadcaster.sendTransform(tf)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdomToTfNode()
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
