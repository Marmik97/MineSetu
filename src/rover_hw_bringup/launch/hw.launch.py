"""Hardware bringup launch file for the physical rover (Pi 5 + dual ESP32-S3 + RPLIDAR + Nav2/SLAM/explore/gas).

Reuses the exact URDF (without Gazebo plugins), TF frame conventions, cliff guard, frontier explorer,
and gas alarm evaluator from the simulation stack. Zero ground-truth topics exist or are read here.
"""

from __future__ import annotations

import copy
import os
from pathlib import Path
import sys
import tempfile

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
import xacro
import yaml


def _as_bool(val: str) -> bool:
    return val.strip().lower() in ("true", "1", "yes")


def _resolve_workspace_dir(ws_arg: str) -> Path:
    if ws_arg.strip():
        return Path(ws_arg).resolve()
    env_ws = os.environ.get("ROVER_WS", "").strip()
    if env_ws and (Path(env_ws) / "config" / "rover.yaml").is_file():
        return Path(env_ws).resolve()
    candidates = [Path.cwd()]
    candidates.extend(Path(get_package_share_directory("rover_hw_bringup")).resolve().parents)
    for cand in candidates:
        if (cand / "config" / "rover.yaml").is_file():
            return cand
    raise FileNotFoundError("Could not locate workspace root containing config/rover.yaml; pass workspace_dir:=/path")


def _resolve_hw_nav2_params(nav2_hw_yaml: Path, controller: str, use_sim_time: bool = False) -> str:
    with nav2_hw_yaml.open("r", encoding="utf-8") as fh:
        nav2 = yaml.safe_load(fh)
    profiles = nav2.pop("controller_profiles", {})
    if controller not in profiles:
        raise ValueError(f"Unsupported controller '{controller}' (expected one of {sorted(profiles.keys())})")

    nav2["controller_server"]["ros__parameters"]["FollowPath"] = copy.deepcopy(profiles[controller])
    for key in (
        "bt_navigator",
        "bt_navigator_navigate_through_poses_rclcpp_node",
        "bt_navigator_navigate_to_pose_rclcpp_node",
        "planner_server",
        "controller_server",
        "behavior_server",
    ):
        if key in nav2 and "ros__parameters" in nav2[key]:
            nav2[key]["ros__parameters"]["use_sim_time"] = use_sim_time
    nav2["local_costmap"]["local_costmap"]["ros__parameters"]["use_sim_time"] = use_sim_time
    nav2["global_costmap"]["global_costmap"]["ros__parameters"]["use_sim_time"] = use_sim_time

    fd, tmp_path = tempfile.mkstemp(prefix=f"rover_hw_nav2_{controller}_", suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as out:
        yaml.safe_dump(nav2, out, sort_keys=False)
    return tmp_path


def _package_exists(pkg_name: str) -> bool:
    try:
        get_package_share_directory(pkg_name)
        return True
    except PackageNotFoundError:
        return False


def _launch_setup(context, *args, **kwargs):
    lidar_on = _as_bool(LaunchConfiguration("lidar").perform(context))
    camera_on = _as_bool(LaunchConfiguration("camera").perform(context))
    explore_on = _as_bool(LaunchConfiguration("explore").perform(context))
    nav_on = _as_bool(LaunchConfiguration("nav").perform(context)) or explore_on
    gas_on = _as_bool(LaunchConfiguration("gas").perform(context))
    rviz_on = _as_bool(LaunchConfiguration("rviz").perform(context))

    motion_port = LaunchConfiguration("motion_port").perform(context).strip()
    sense_port = LaunchConfiguration("sense_port").perform(context).strip()
    lidar_port_arg = LaunchConfiguration("lidar_port").perform(context).strip()
    lidar_baud_arg = LaunchConfiguration("lidar_baudrate").perform(context).strip()
    laser_yaw_arg = LaunchConfiguration("laser_yaw_offset_rad").perform(context).strip()
    controller = LaunchConfiguration("controller").perform(context).strip().lower()
    use_composition = _as_bool(LaunchConfiguration("use_composition").perform(context))
    gas_prewarmed = _as_bool(LaunchConfiguration("gas_prewarmed").perform(context))
    ws_dir = _resolve_workspace_dir(LaunchConfiguration("workspace_dir").perform(context))

    driver_cfg_path = ws_dir / "config" / "hw" / "driver_hw.yaml"
    driver_cfg = yaml.safe_load(driver_cfg_path.read_text(encoding="utf-8"))["base_driver"]

    lidar_port = lidar_port_arg or str(driver_cfg.get("lidar_port", "/dev/ttyUSB0"))
    lidar_baud = int(lidar_baud_arg) if lidar_baud_arg else int(driver_cfg.get("lidar_baudrate", 115200))
    laser_yaw = float(laser_yaw_arg) if laser_yaw_arg else float(driver_cfg.get("laser_yaw_offset_rad", 0.0))

    # 1. Existing URDF (zero simulation/Gazebo plugins)
    desc_share = Path(get_package_share_directory("rover_description"))
    robot_desc_xml = xacro.process_file(
        str(desc_share / "urdf" / "rover.urdf.xacro"),
        mappings={
            "rover_config": str(ws_dir / "config" / "rover.yaml"),
            "sensors_config": str(ws_dir / "config" / "sensors.yaml"),
            "cad_config": str(ws_dir / "config" / "cad_rover.yaml"),
            "video_cam_config": str(ws_dir / "config" / "video_cam.yaml"),
            "cad_visual": "false",
            "video_cam": "false",
        },
    ).toxml()

    actions = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_desc_xml, "use_sim_time": False}],
        ),
        # Static mounting offset from URDF lidar_link to sllidar_ros2 'laser' frame
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="lidar_to_laser_tf",
            output="screen",
            arguments=[
                "--x", "0.0",
                "--y", "0.0",
                "--z", "0.0",
                "--yaw", f"{laser_yaw:.6f}",
                "--pitch", "0.0",
                "--roll", "0.0",
                "--frame-id", "lidar_link",
                "--child-frame-id", "laser",
            ],
            parameters=[{"use_sim_time": False}],
        ),
        # 2. UART base_driver (Board A motion + Board B sensing)
        Node(
            package="rover_hw_driver",
            executable="base_driver",
            name="base_driver",
            output="screen",
            parameters=[
                {
                    "config_file": str(driver_cfg_path),
                    "motion_port": motion_port,
                    "sense_port": sense_port,
                    "cmd_vel_topic": "/cmd_vel_nav",
                    "use_sim_time": False,
                }
            ],
        ),
        # 3. Tuned hardware EKF (odom -> base_link TF + /odometry/filtered)
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[
                str(ws_dir / "config" / "hw" / "ekf_hw.yaml"),
                {"use_sim_time": False},
            ],
        ),
        # 4. Odometry covariance & wheel-vs-gyro disagreement monitor
        Node(
            package="rover_hw_driver",
            executable="odom_diagnostics",
            name="odom_diagnostics",
            output="screen",
            parameters=[
                {
                    "config_file": str(driver_cfg_path),
                    "use_sim_time": False,
                }
            ],
        ),
    ]

    # 5. Gas screening adapter
    if gas_on:
        actions.append(
            Node(
                package="rover_hw_driver",
                executable="gas_adapter",
                name="gas_adapter",
                output="screen",
                parameters=[
                    {
                        "hw_gas_config": str(ws_dir / "config" / "hw" / "gas_sensors.yaml"),
                        "alarm_gas_config": str(ws_dir / "config" / "gas.yaml"),
                        "prewarmed": gas_prewarmed,
                        "use_sim_time": False,
                    }
                ],
            )
        )

    # 6. RPLIDAR A1 via sllidar_ros2 (remapped to /scan_raw) + scan_mask_node (/scan_raw -> /scan)
    if lidar_on:
        if _package_exists("sllidar_ros2"):
            actions.append(
                Node(
                    package="sllidar_ros2",
                    executable="sllidar_node",
                    name="sllidar_node",
                    output="screen",
                    parameters=[
                        {
                            "channel_type": "serial",
                            "serial_port": lidar_port,
                            "serial_baudrate": lidar_baud,
                            "frame_id": "laser",
                            "inverted": False,
                            "angle_compensate": True,
                            "scan_mode": "Sensitivity",
                            "use_sim_time": False,
                        }
                    ],
                    remappings=[("scan", "/scan_raw")],
                )
            )
        else:
            print(
                "[hw.launch.py] WARNING: sllidar_ros2 package not found on this machine; skipping sllidar_node (scan_mask_node still started).",
                file=sys.stderr,
                flush=True,
            )

        actions.append(
            Node(
                package="rover_nav",
                executable="scan_mask_node",
                name="scan_mask_node",
                output="screen",
                parameters=[
                    {"config_file": str(ws_dir / "config" / "lidar_mask.yaml")},
                    {"use_sim_time": False},
                ],
            )
        )

    # 7. Optional camera node (v4l2_camera on Pi)
    if camera_on:
        if _package_exists("v4l2_camera"):
            actions.append(
                Node(
                    package="v4l2_camera",
                    executable="v4l2_camera_node",
                    name="v4l2_camera",
                    namespace="camera",
                    output="screen",
                    parameters=[
                        {
                            "video_device": "/dev/video0",
                            "image_size": [1280, 800],
                            "camera_frame_id": "camera_optical_frame",
                            "use_sim_time": False,
                        }
                    ],
                )
            )
        else:
            print(
                "[hw.launch.py] WARNING: v4l2_camera package not found on this machine; skipping camera node.",
                file=sys.stderr,
                flush=True,
            )

    # 8. SLAM + Nav2 + VL53L1X cliff_detector + velocity_guard
    if nav_on:
        actions.append(
            Node(
                package="slam_toolbox",
                executable="async_slam_toolbox_node",
                name="slam_toolbox",
                output="screen",
                parameters=[
                    str(ws_dir / "config" / "hw" / "slam_hw.yaml"),
                    {"use_sim_time": False},
                ],
            )
        )

        cliff_hw_cfg = str(ws_dir / "config" / "hw" / "cliff_guard_hw.yaml")
        actions.extend(
            [
                Node(
                    package="rover_nav",
                    executable="cliff_detector",
                    name="cliff_detector",
                    output="screen",
                    parameters=[{"config_file": cliff_hw_cfg, "use_sim_time": False}],
                ),
                Node(
                    package="rover_nav",
                    executable="velocity_guard",
                    name="velocity_guard",
                    output="screen",
                    parameters=[{"config_file": cliff_hw_cfg, "use_sim_time": False}],
                ),
            ]
        )

        nav2_params = _resolve_hw_nav2_params(ws_dir / "config" / "hw" / "nav2_hw.yaml", controller, use_sim_time=False)
        lifecycle_nodes = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]
        cmd_vel_remap = [("cmd_vel", "/cmd_vel_in")]

        if use_composition:
            actions.append(
                ComposableNodeContainer(
                    name="nav2_container",
                    namespace="",
                    package="rclcpp_components",
                    executable="component_container_isolated",
                    output="screen",
                    parameters=[nav2_params, {"use_sim_time": False}],
                    composable_node_descriptions=[
                        ComposableNode(
                            package="nav2_controller",
                            plugin="nav2_controller::ControllerServer",
                            name="controller_server",
                            parameters=[nav2_params],
                            remappings=cmd_vel_remap,
                        ),
                        ComposableNode(
                            package="nav2_planner",
                            plugin="nav2_planner::PlannerServer",
                            name="planner_server",
                            parameters=[nav2_params],
                        ),
                        ComposableNode(
                            package="nav2_behaviors",
                            plugin="behavior_server::BehaviorServer",
                            name="behavior_server",
                            parameters=[nav2_params],
                            remappings=cmd_vel_remap,
                        ),
                        ComposableNode(
                            package="nav2_bt_navigator",
                            plugin="nav2_bt_navigator::BtNavigator",
                            name="bt_navigator",
                            parameters=[nav2_params],
                        ),
                        ComposableNode(
                            package="nav2_lifecycle_manager",
                            plugin="nav2_lifecycle_manager::LifecycleManager",
                            name="lifecycle_manager_navigation",
                            parameters=[
                                {
                                    "use_sim_time": False,
                                    "autostart": True,
                                    "node_names": lifecycle_nodes,
                                }
                            ],
                        ),
                    ],
                )
            )
        else:
            actions.extend(
                [
                    Node(
                        package="nav2_controller",
                        executable="controller_server",
                        name="controller_server",
                        output="screen",
                        parameters=[nav2_params],
                        remappings=cmd_vel_remap,
                    ),
                    Node(
                        package="nav2_planner",
                        executable="planner_server",
                        name="planner_server",
                        output="screen",
                        parameters=[nav2_params],
                    ),
                    Node(
                        package="nav2_behaviors",
                        executable="behavior_server",
                        name="behavior_server",
                        output="screen",
                        parameters=[nav2_params],
                        remappings=cmd_vel_remap,
                    ),
                    Node(
                        package="nav2_bt_navigator",
                        executable="bt_navigator",
                        name="bt_navigator",
                        output="screen",
                        parameters=[nav2_params],
                    ),
                    Node(
                        package="nav2_lifecycle_manager",
                        executable="lifecycle_manager",
                        name="lifecycle_manager_navigation",
                        output="screen",
                        parameters=[
                            {
                                "use_sim_time": False,
                                "autostart": True,
                                "node_names": lifecycle_nodes,
                            }
                        ],
                    ),
                ]
            )

    # 9. Autonomous frontier explorer with hardware watchdog enabled
    if explore_on:
        actions.append(
            Node(
                package="rover_nav",
                executable="frontier_explorer",
                name="frontier_explorer",
                output="screen",
                parameters=[
                    {
                        "config_file": str(ws_dir / "config" / "hw" / "explore_hw.yaml"),
                        "use_sim_time": False,
                    }
                ],
            )
        )

    # 10. Optional RViz
    if rviz_on:
        nav_share = Path(get_package_share_directory("rover_nav"))
        rviz_file = nav_share / "rviz" / ("explore.rviz" if explore_on else "nav.rviz")
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", str(rviz_file)],
                parameters=[{"use_sim_time": False}],
            )
        )

    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("lidar", default_value="true", description="Start RPLIDAR sllidar_ros2 + scan_mask_node."),
            DeclareLaunchArgument("camera", default_value="false", description="Start V4L2 onboard camera node."),
            DeclareLaunchArgument("nav", default_value="false", description="Start slam_toolbox + Nav2 + cliff_detector + velocity_guard."),
            DeclareLaunchArgument("explore", default_value="false", description="Start autonomous frontier_explorer (implies nav:=true)."),
            DeclareLaunchArgument("gas", default_value="true", description="Start gas_adapter screening pipeline."),
            DeclareLaunchArgument("rviz", default_value="false", description="Start RViz2."),
            DeclareLaunchArgument("motion_port", default_value="", description="Override Board A serial device path."),
            DeclareLaunchArgument("sense_port", default_value="", description="Override Board B serial device path."),
            DeclareLaunchArgument("lidar_port", default_value="", description="Override RPLIDAR serial device path."),
            DeclareLaunchArgument("lidar_baudrate", default_value="", description="Override RPLIDAR serial baudrate."),
            DeclareLaunchArgument("laser_yaw_offset_rad", default_value="", description="Mounting yaw offset [rad] from lidar_link to laser frame."),
            DeclareLaunchArgument("controller", default_value="rpp", description="Nav2 controller profile (rpp|mppi)."),
            DeclareLaunchArgument("use_composition", default_value="true", description="Run Nav2 inside component_container_isolated."),
            DeclareLaunchArgument("gas_prewarmed", default_value="false", description="Bypass gas warm-up delay (bench testing only)."),
            DeclareLaunchArgument("workspace_dir", default_value="", description="Optional workspace root override."),
            OpaqueFunction(function=_launch_setup),
        ]
    )
