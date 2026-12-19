"""Republish Gazebo ground-truth Odometry on /ground_truth/pose as PoseStamped (frame_id='map')."""

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class GtPoseRelayNode(Node):
    """Adapts /sim/gt_odom (Odometry) -> /ground_truth/pose (PoseStamped, frame_id='map')."""

    def __init__(self) -> None:
        super().__init__("gt_pose_relay")
        self._pub = self.create_publisher(PoseStamped, "/ground_truth/pose", qos_profile_sensor_data)
        self._sub = self.create_subscription(
            Odometry,
            "/sim/gt_odom",
            self._on_odom,
            qos_profile_sensor_data,
       )

    def _on_odom(self, msg: Odometry) -> None:
        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "map"
        out.pose = msg.pose.pose
        self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GtPoseRelayNode()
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
