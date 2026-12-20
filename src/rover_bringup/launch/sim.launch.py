"""Top-level simulator-agnostic bringup launch wrapper for the rover."""

import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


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
    sim = LaunchConfiguration("sim").perform(context).strip()
    if sim == "hw":
        print("sim:=hw is not implemented yet.", file=sys.stderr, flush=True)
        sys.exit(0)
    if sim != "gz":
        print(f"Unsupported sim backend '{sim}' (expected 'gz' or 'hw').", file=sys.stderr, flush=True)
        sys.exit(1)

    world_id = LaunchConfiguration("world_id").perform(context)
    world_seed = LaunchConfiguration("world_seed").perform(context)
    gui = LaunchConfiguration("gui").perform(context)
    tf_source = LaunchConfiguration("tf_source").perform(context)
    support_model = LaunchConfiguration("support_model").perform(context).strip()
    cad_visual = LaunchConfiguration("cad_visual").perform(context).strip()
    video_cam = LaunchConfiguration("video_cam").perform(context).strip()
    look = LaunchConfiguration("look").perform(context).strip()
    look_open_top = LaunchConfiguration("look_open_top").perform(context).strip()
    gui_config = LaunchConfiguration("gui_config").perform(context).strip()
    cliff_guard = LaunchConfiguration("cliff_guard").perform(context).lower() in ("true", "1", "yes")
    enable_cmd_vel_relay = LaunchConfiguration("cmd_vel_relay").perform(context).lower() in ("true", "1", "yes")
    enable_gas = LaunchConfiguration("gas").perform(context).lower() in ("true", "1", "yes")
    gas_profile = LaunchConfiguration("gas_profile").perform(context).strip()
    gas_prewarmed = LaunchConfiguration("gas_prewarmed").perform(context).lower() in ("true", "1", "yes")
    gas_csv_path_arg = LaunchConfiguration("gas_csv_path").perform(context).strip()
    rover_cfg_arg = LaunchConfiguration("rover_config").perform(context).strip()
    sensors_cfg_arg = LaunchConfiguration("sensors_config").perform(context).strip()
    ekf_cfg_arg = LaunchConfiguration("ekf_config").perform(context).strip()
    hw_profile = LaunchConfiguration("hw_profile").perform(context).strip()
    hw_enable_bias_cal = LaunchConfiguration("hw_enable_bias_cal").perform(context).strip()
    hw_profile_on = hw_profile.lower() in ("true", "1", "yes")
    if hw_profile_on:
        look = "false"
        look_open_top = "false"
        cad_visual = "false"
    ws_dir = _resolve_workspace_dir(LaunchConfiguration("workspace_dir").perform(context))

    rover_cfg = rover_cfg_arg or str(ws_dir / "config" / "rover.yaml")
    sensors_cfg = sensors_cfg_arg or str(ws_dir / "config" / "sensors.yaml")
    desc_share = Path(get_package_share_directory("rover_description"))
    robot_desc_xml = xacro.process_file(
        str(desc_share / "urdf" / "rover.urdf.xacro"),
        mappings={
            "rover_config": rover_cfg,
            "sensors_config": sensors_cfg,
            "video_cam_config": str(ws_dir / "config" / "video_cam.yaml"),
            "support_model": support_model,
            "cad_visual": cad_visual,
            "video_cam": video_cam,
        },
   ).toxml()

    # Lazily resolve sim_gz at runtime so rover_bringup has no package dependency on sim_gz or ros_gz_*.
    sim_gz_share = Path(get_package_share_directory("sim_gz"))
    gz_backend = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(sim_gz_share / "launch" / "gz_sim.launch.py")),
        launch_arguments={
            "world_id": world_id,
            "world_seed": world_seed,
            "gui": gui,
            "workspace_dir": str(ws_dir),
            "support_model": support_model,
            "cad_visual": cad_visual,
            "video_cam": video_cam,
            "look": look,
            "look_open_top": look_open_top,
            "gui_config": gui_config,
            "rover_config": rover_cfg,
            "sensors_config": sensors_cfg,
            "hw_profile": hw_profile,
            "hw_enable_bias_cal": hw_enable_bias_cal,
        }.items(),
   )

    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": robot_desc_xml},
            {"use_sim_time": True},
        ],
   )

    cliff_cfg_file = str(ws_dir / "config" / "cliff_guard.yaml")
    vel_nodes = []
    if cliff_guard:
        vel_nodes = [
            Node(
                package="rover_nav",
                executable="cliff_detector",
                name="cliff_detector",
                output="screen",
                parameters=[{"config_file": cliff_cfg_file, "use_sim_time": True}],
           ),
            Node(
                package="rover_nav",
                executable="velocity_guard",
                name="velocity_guard",
                output="screen",
                parameters=[{"config_file": cliff_cfg_file, "use_sim_time": True}],
           ),
        ]
    elif enable_cmd_vel_relay:
        vel_nodes = [
            Node(
                package="rover_bringup",
                executable="cmd_vel_relay.py",
                name="cmd_vel_relay",
                output="screen",
                parameters=[{"use_sim_time": True}],
           )
        ]

    ekf_nodes = []
    if tf_source == "ekf":
        ekf_yaml = (
            ekf_cfg_arg
            if ekf_cfg_arg
            else str(ws_dir / "config" / ("hw/ekf_hw.yaml" if hw_profile_on else "ekf.yaml"))
        )
        tf_node = Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[
                ekf_yaml,
                {"use_sim_time": True},
            ],
       )
        if hw_profile_on:
            ekf_nodes.append(
                Node(
                    package="rover_hw_driver",
                    executable="odom_diagnostics",
                    name="odom_diagnostics",
                    output="screen",
                    parameters=[
                        {"config_file": str(ws_dir / "config" / "hw" / "driver_hw.yaml")},
                        {"use_sim_time": True},
                    ],
                )
            )
    elif tf_source == "gt":
        tf_node = Node(
            package="rover_bringup",
            executable="odom_to_tf.py",
            name="odom_to_tf",
            output="screen",
            parameters=[{"use_sim_time": True}, {"tf_source": "gt"}],
       )
    else:
        print(f"Unsupported tf_source '{tf_source}' (expected 'ekf' or 'gt').", file=sys.stderr, flush=True)
        sys.exit(1)

    gas_nodes = []
    if enable_gas:
        gas_csv = gas_csv_path_arg or str(ws_dir / "logs" / f"gas_{world_id}_s{world_seed}.csv")
        gas_nodes = [
            Node(
                package="rover_gas",
                executable="gas_sim_node",
                name="gas_sim_node",
                output="screen",
                parameters=[
                    {
                        "config_path": str(ws_dir / "config" / "gas.yaml"),
                        "world_id": world_id,
                        "seed": int(world_seed),
                        "alarm_profile": gas_profile,
                        "prewarmed": gas_prewarmed,
                        "csv_log_path": gas_csv,
                        "sim_only": True,
                        "use_sim_time": True,
                    }
                ],
           )
        ]

    return [
        gz_backend,
        robot_state_pub,
        *vel_nodes,
        tf_node,
        *ekf_nodes,
        *gas_nodes,
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("sim", default_value="gz", description="Simulation backend (gz|hw)."),
            DeclareLaunchArgument("world_id", default_value="corridor_long", description="World generator ID."),
            DeclareLaunchArgument("world_seed", default_value="1", description="World RNG seed."),
            DeclareLaunchArgument("gui", default_value="false", description="Run with Gazebo GUI (true|false)."),
            DeclareLaunchArgument("tf_source", default_value="ekf", description="odom->base_link TF source (ekf|gt; gt is diagnostic only)."),
            DeclareLaunchArgument("support_model", default_value="", description="Optional override for rover.support_model."),
            DeclareLaunchArgument("cad_visual", default_value="false", description="Use decimated merged CAD STL visual mesh (true|false)."),
            DeclareLaunchArgument("video_cam", default_value="false", description="Enable optional chase camera sensor on /video_cam/image_raw (true|false)."),
            DeclareLaunchArgument("look", default_value="false", description="Enable  dark mine-look world and rover headlamp (true|false)."),
            DeclareLaunchArgument("look_open_top", default_value="false", description="Remove ceiling visual in look mode for free-camera overview shots (true|false)."),
            DeclareLaunchArgument("gui_config", default_value="", description="Optional Gazebo Fortress GUI config path (passed via --gui-config when gui:=true)."),
            DeclareLaunchArgument("cliff_guard", default_value="false", description="Enable cliff_detector + velocity_guard in place of cmd_vel_relay."),
            DeclareLaunchArgument("cmd_vel_relay", default_value="true", description="Launch pass-through cmd_vel_relay when cliff_guard is false."),
            DeclareLaunchArgument("gas", default_value="false", description="Enable sim-only gas_sim_node (true|false)."),
            DeclareLaunchArgument("gas_profile", default_value="NIOSH_OSHA", description="Gas screening-flag profile (NIOSH_OSHA|DGMS_CMR)."),
            DeclareLaunchArgument("gas_prewarmed", default_value="true", description="Start gas sensors prewarmed (true|false)."),
            DeclareLaunchArgument("gas_csv_path", default_value="", description="Optional CSV log output path for gas_sim_node."),
            DeclareLaunchArgument("rover_config", default_value="", description="Optional override path for rover.yaml."),
            DeclareLaunchArgument("sensors_config", default_value="", description="Optional override path for sensors.yaml."),
            DeclareLaunchArgument("ekf_config", default_value="", description="Optional override path for ekf yaml."),
            DeclareLaunchArgument("hw_profile", default_value="false", description="Enable hardware-profile simulation limits and EKF (default false)."),
            DeclareLaunchArgument("hw_enable_bias_cal", default_value="true", description="Enable 3s startup gyro bias calibration in hw_profile."),
            DeclareLaunchArgument("workspace_dir", default_value="", description="Optional workspace root override."),
            OpaqueFunction(function=_launch_setup),
        ]
   )
