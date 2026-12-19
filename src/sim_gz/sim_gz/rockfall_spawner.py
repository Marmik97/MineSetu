"""Sim-time spawner for scheduled t_spawn rockfall blocks in Ignition Gazebo Fortress.

Subscribes only to /clock (no new ROS topics) and spawns static box models via ros_gz_sim create.
"""

import subprocess
from pathlib import Path

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
import yaml


def _boulder_sdf(name: str, sx: float, sy: float, sz: float, mu: float, mu2: float) -> str:
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="col">
        <geometry><box><size>{sx:.6f} {sy:.6f} {sz:.6f}</size></box></geometry>
        <surface><friction><ode><mu>{mu:.6f}</mu><mu2>{mu2:.6f}</mu2></ode></friction></surface>
      </collision>
      <visual name="vis">
        <geometry><box><size>{sx:.6f} {sy:.6f} {sz:.6f}</size></box></geometry>
        <material>
          <ambient>0.32 0.30 0.28 1.0</ambient>
          <diffuse>0.32 0.30 0.28 1.0</diffuse>
          <specular>0.10 0.10 0.10 1.0</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""


class RockfallSpawner(Node):
    def __init__(self) -> None:
        super().__init__("rockfall_spawner")
        self.declare_parameter("world_yaml", "")
        self.declare_parameter("world_name", "")
        self.declare_parameter("friction_mu", 1.0)
        self.declare_parameter("friction_mu2", 1.0)

        world_yaml = Path(str(self.get_parameter("world_yaml").value))
        self.world_name = str(self.get_parameter("world_name").value)
        self.mu = float(self.get_parameter("friction_mu").value)
        self.mu2 = float(self.get_parameter("friction_mu2").value)

        spec = yaml.safe_load(world_yaml.read_text(encoding="utf-8"))
        self.pending = []
        for idx, blk in enumerate(spec.get("features", {}).get("blocks", [])):
            t_sp = blk.get("t_spawn")
            if t_sp is None:
                continue
            self.pending.append(
                {
                    "name": str(blk.get("id", f"rockfall_blk_{idx:02d}")),
                    "t_spawn": float(t_sp),
                    "pos": [float(v) for v in blk["pos"]],
                    "size": [float(v) for v in blk["size"]],
                    "spawned": False,
                }
           )
        self.sub = self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.get_logger().info(f"Armed {len(self.pending)} scheduled rockfall block(s) for {self.world_name}")

    def _on_clock(self, msg: Clock) -> None:
        t = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        for item in self.pending:
            if item["spawned"] or t < item["t_spawn"]:
                continue
            item["spawned"] = True
            sx, sy, sz = item["size"]
            bx, by = item["pos"]
            sdf_xml = _boulder_sdf(item["name"], sx, sy, sz, self.mu, self.mu2)
            cmd = [
                "ros2", "run", "ros_gz_sim", "create",
                "-world", self.world_name,
                "-name", item["name"],
                "-string", sdf_xml,
                "-x", f"{bx:.6f}",
                "-y", f"{by:.6f}",
                "-z", f"{sz / 2.0:.6f}",
            ]
            subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.get_logger().info(f"Spawned {item['name']} at t={t:.2f}s ({bx:.2f}, {by:.2f}, z={sz/2.0:.2f})")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RockfallSpawner()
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
