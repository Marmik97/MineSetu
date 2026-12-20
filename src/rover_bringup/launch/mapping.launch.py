"""Mapping launch file: sim.launch.py + scan_mask_node + slam_toolbox (online_async)."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _resolve_workspace_dir(ws_arg: str) -> Path:
    if ws_arg.strip():
        return Path(ws_arg).resolve()
    env_ws = os.environ.get("ROVER_WS", "").strip()
    if env_ws:
        return Path(env_ws).resolve()
    candidates = [Path.cwd()]
    candidates.extend(Path(get_package_share_directory("rover_bringup")).resolve().parents)
    for cand in candidates:
        if (cand / "config" / "rover.yaml").is_file():
            return cand
    raise FileNotFoundError("Could not locate workspace root containing config/rover.yaml; pass workspace_dir:=/path")


def _launch_setup(context, *args, **kwargs):
    sim = LaunchConfiguration("sim").perform(context)
    world_id = LaunchConfiguration("world_id").perform(context)
    world_seed = LaunchConfiguration("world_seed").perform(context)
    fov_mode = LaunchConfiguration("fov_mode")
    gui = LaunchConfiguration("gui").perform(context)
    cad_visual = LaunchConfiguration("cad_visual").perform(context).strip()
    video_cam = LaunchConfiguration("video_cam").perform(context).strip()
    look = LaunchConfiguration("look").perform(context).strip()
    look_open_top = LaunchConfiguration("look_open_top").perform(context).strip()
    gui_config = LaunchConfiguration("gui_config").perform(context).strip()
    tf_source = LaunchConfiguration("tf_source").perform(context)
    slam_debug = LaunchConfiguration("slam_debug").perform(context).lower() in ("true", "1", "yes")
    cliff_guard = LaunchConfiguration("cliff_guard").perform(context)
    cmd_vel_relay = LaunchConfiguration("cmd_vel_relay").perform(context)
    gas = LaunchConfiguration("gas").perform(context)
    gas_profile = LaunchConfiguration("gas_profile").perform(context)
    gas_prewarmed = LaunchConfiguration("gas_prewarmed").perform(context)
    gas_csv_path = LaunchConfiguration("gas_csv_path").perform(context)
    hw_profile = LaunchConfiguration("hw_profile").perform(context).strip()
    hw_profile_on = hw_profile.lower() in ("true", "1", "yes")
    ws_dir = _resolve_workspace_dir(LaunchConfiguration("workspace_dir").perform(context))

    cpu_prefix = None
    if hw_profile_on:
        hp = yaml.safe_load((ws_dir / "config" / "hw" / "sim_hw_profile.yaml").read_text(encoding="utf-8"))["hw_profile"]
        cpu_prefix = f"taskset -c {hp.get('cpu_affinity_cores', '0-3')}"

    bringup_share = Path(get_package_share_directory("rover_bringup"))

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup_share / "launch" / "sim.launch.py")),
        launch_arguments={
            "sim": sim,
            "world_id": world_id,
            "world_seed": world_seed,
            "gui": gui,
            "cad_visual": cad_visual,
            "video_cam": video_cam,
            "look": look,
            "look_open_top": look_open_top,
            "gui_config": gui_config,
            "tf_source": tf_source,
            "cliff_guard": cliff_guard,
            "cmd_vel_relay": cmd_vel_relay,
            "gas": gas,
            "gas_profile": gas_profile,
            "gas_prewarmed": gas_prewarmed,
            "gas_csv_path": gas_csv_path,
            "hw_profile": hw_profile,
            "hw_enable_bias_cal": LaunchConfiguration("hw_enable_bias_cal").perform(context).strip(),
            "ekf_config": LaunchConfiguration("ekf_config").perform(context).strip(),
            "workspace_dir": str(ws_dir),
        }.items(),
   )

    scan_mask_node = Node(
        package="rover_nav",
        executable="scan_mask_node",
        name="scan_mask_node",
        output="screen",
        prefix=cpu_prefix,
        parameters=[
            {"config_file": str(ws_dir / "config" / "lidar_mask.yaml")},
            {"fov_mode": ParameterValue(fov_mode, value_type=str)},
            {"use_sim_time": True},
        ],
   )

    slam_yaml = str(ws_dir / "config" / ("hw/slam_hw.yaml" if hw_profile_on else "slam_toolbox.yaml"))
    slam_toolbox_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        prefix=cpu_prefix,
        parameters=[
            slam_yaml,
            {"use_sim_time": True, "debug_logging": slam_debug},
        ],
   )

    return [sim_launch, scan_mask_node, slam_toolbox_node]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("sim", default_value="gz", description="Simulation backend (gz|hw)."),
            DeclareLaunchArgument("world_id", default_value="corridor_long", description="World generator ID."),
            DeclareLaunchArgument("world_seed", default_value="1", description="World RNG seed."),
            DeclareLaunchArgument("fov_mode", default_value="360", description="LiDAR FOV mask mode (360|front180|custom_sectors)."),
            DeclareLaunchArgument("gui", default_value="false", description="Run with Gazebo GUI (true|false)."),
            DeclareLaunchArgument("cad_visual", default_value="false", description="Use decimated merged CAD STL visual mesh (true|false)."),
            DeclareLaunchArgument("video_cam", default_value="false", description="Enable optional chase camera sensor on /video_cam/image_raw (true|false)."),
            DeclareLaunchArgument("look", default_value="false", description="Enable  dark mine-look world and rover headlamp (true|false)."),
            DeclareLaunchArgument("look_open_top", default_value="false", description="Remove ceiling visual in look mode for free-camera overview shots (true|false)."),
            DeclareLaunchArgument("gui_config", default_value="", description="Optional Gazebo Fortress GUI config path (passed via --gui-config when gui:=true)."),
            DeclareLaunchArgument("tf_source", default_value="ekf", description="odom->base_link TF source (ekf|gt; gt is diagnostic only)."),
            DeclareLaunchArgument("slam_debug", default_value="false", description="Enable slam_toolbox debug_logging (true|false)."),
            DeclareLaunchArgument("cliff_guard", default_value="false", description="Enable cliff_detector + velocity_guard in sim.launch.py."),
            DeclareLaunchArgument("cmd_vel_relay", default_value="true", description="Enable pass-through cmd_vel_relay in sim.launch.py when cliff_guard is false."),
            DeclareLaunchArgument("gas", default_value="false", description="Enable sim-only gas_sim_node (true|false)."),
            DeclareLaunchArgument("gas_profile", default_value="NIOSH_OSHA", description="Gas screening-flag profile (NIOSH_OSHA|DGMS_CMR)."),
            DeclareLaunchArgument("gas_prewarmed", default_value="true", description="Start gas sensors prewarmed (true|false)."),
            DeclareLaunchArgument("gas_csv_path", default_value="", description="Optional CSV log output path for gas_sim_node."),
            DeclareLaunchArgument("hw_profile", default_value="false", description="Enable hardware-profile SLAM config and 4-core CPU pinning (default false)."),
            DeclareLaunchArgument("hw_enable_bias_cal", default_value="true", description="Enable 3s startup gyro bias calibration in hw_profile."),
            DeclareLaunchArgument("ekf_config", default_value="", description="Optional override path for EKF yaml (default: sim or hw config)."),
            DeclareLaunchArgument("workspace_dir", default_value="", description="Optional workspace root override."),
            OpaqueFunction(function=_launch_setup),
        ]
   )
