"""Independent velocity guard node: sits between /cmd_vel_in and /cmd_vel (non-BT safety layer)."""

from pathlib import Path

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, Float32
import yaml

from rover_nav.cliff_logic import filter_cmd_vel


class VelocityGuardNode(Node):
    """Filters /cmd_vel_in -> /cmd_vel; blocks forward motion when a cliff is within d_stop."""

    def __init__(self) -> None:
        super().__init__("velocity_guard")
        self.declare_parameter("config_file", "")
        cfg_arg = self.get_parameter("config_file").get_parameter_value().string_value.strip()
        cfg = self._load_config(cfg_arg)
        vc = cfg["velocity_guard"]

        self._latency_s: float = float(vc["latency_s"])
        self._a_brake: float = float(vc["a_brake_mps2"])
        self._margin_m: float = float(vc["margin_m"])
        self._fwd_eps: float = float(vc["forward_eps_mps"])

        self._cliff_detected: bool = False
        self._cliff_distance_m: float = float("inf")
        self._current_v_mps: float = 0.0
        self._has_filtered_odom: bool = False
        self._last_cmd_in: Twist = Twist()
        self._was_blocked: bool = False

        rel_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._pub_cmd = self.create_publisher(Twist, str(vc["cmd_vel_out_topic"]), 10)

        self.create_subscription(Twist, str(vc["cmd_vel_in_topic"]), self._on_cmd_in, 10)
        self.create_subscription(Bool, str(vc["cliff_detected_topic"]), self._on_cliff_det, rel_qos)
        self.create_subscription(Float32, str(vc["cliff_distance_topic"]), self._on_cliff_dist, rel_qos)
        self.create_subscription(Odometry, str(vc["odom_topic"]), self._on_filtered_odom, qos_profile_sensor_data)
        self.create_subscription(Odometry, str(vc["wheel_odom_topic"]), self._on_wheel_odom, qos_profile_sensor_data)

    @staticmethod
    def _load_config(cfg_arg: str) -> dict:
        if cfg_arg:
            p = Path(cfg_arg)
            if p.is_file():
                return yaml.safe_load(p.read_text(encoding="utf-8"))
        for cand in [Path.cwd() / "config" / "cliff_guard.yaml", *(par / "config" / "cliff_guard.yaml" for par in Path(__file__).resolve().parents)]:
            if cand.is_file():
                return yaml.safe_load(cand.read_text(encoding="utf-8"))
        raise FileNotFoundError("Could not locate config/cliff_guard.yaml; pass config_file parameter.")

    def _on_filtered_odom(self, msg: Odometry) -> None:
        self._has_filtered_odom = True
        self._current_v_mps = float(msg.twist.twist.linear.x)

    def _on_wheel_odom(self, msg: Odometry) -> None:
        if not self._has_filtered_odom:
            self._current_v_mps = float(msg.twist.twist.linear.x)

    def _on_cliff_det(self, msg: Bool) -> None:
        self._cliff_detected = bool(msg.data)
        self._maybe_preempt_stop()

    def _on_cliff_dist(self, msg: Float32) -> None:
        self._cliff_distance_m = float(msg.data)
        self._maybe_preempt_stop()

    def _maybe_preempt_stop(self) -> None:
        """Immediately emit a zero-forward Twist if a cliff appears while driving forward."""
        out_vx, out_wz, blocked = filter_cmd_vel(
            cmd_vx=float(self._last_cmd_in.linear.x),
            cmd_wz=float(self._last_cmd_in.angular.z),
            cliff_detected=self._cliff_detected,
            cliff_distance_m=self._cliff_distance_m,
            current_v_mps=self._current_v_mps,
            latency_s=self._latency_s,
            a_brake_mps2=self._a_brake,
            margin_m=self._margin_m,
            forward_eps_mps=self._fwd_eps,
       )
        if blocked and not self._was_blocked:
            out = Twist()
            out.linear.x = out_vx
            out.angular.z = out_wz
            self._pub_cmd.publish(out)
        self._was_blocked = blocked

    def _on_cmd_in(self, msg: Twist) -> None:
        self._last_cmd_in = msg
        out_vx, out_wz, blocked = filter_cmd_vel(
            cmd_vx=float(msg.linear.x),
            cmd_wz=float(msg.angular.z),
            cliff_detected=self._cliff_detected,
            cliff_distance_m=self._cliff_distance_m,
            current_v_mps=self._current_v_mps,
            latency_s=self._latency_s,
            a_brake_mps2=self._a_brake,
            margin_m=self._margin_m,
            forward_eps_mps=self._fwd_eps,
       )
        self._was_blocked = blocked
        out = Twist()
        out.linear.x = out_vx
        out.linear.y = float(msg.linear.y)
        out.linear.z = float(msg.linear.z)
        out.angular.x = float(msg.angular.x)
        out.angular.y = float(msg.angular.y)
        out.angular.z = out_wz
        self._pub_cmd.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VelocityGuardNode()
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
