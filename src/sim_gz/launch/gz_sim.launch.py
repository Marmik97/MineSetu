"""Gazebo Fortress simulation backend launch file (sim_gz only)."""

import os
from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml


def _resolve_workspace_dir(ws_arg: str) -> Path:
    if ws_arg.strip():
        return Path(ws_arg).resolve()
    env_ws = os.environ.get("ROVER_WS", "").strip()
    if env_ws:
        return Path(env_ws).resolve()
    candidates = [Path.cwd()]
    candidates.extend(Path(get_package_share_directory("sim_gz")).resolve().parents)
    for cand in candidates:
        if (cand / "config" / "rover.yaml").is_file():
            return cand
    raise FileNotFoundError("Could not locate workspace root containing config/rover.yaml; pass workspace_dir:=/path")


def _ensure_world(ws_dir: Path, world_id: str, world_seed: int) -> tuple[Path, Path]:
    worlds_dir = ws_dir / "worlds"
    prefix = f"{world_id}_s{world_seed}"
    sdf_path = worlds_dir / f"{prefix}.sdf"
    world_yaml_path = worlds_dir / f"{prefix}.world.yaml"

    if not sdf_path.is_file() or not world_yaml_path.is_file():
        from rover_worlds.ground_truth import write_ground_truth
        from rover_worlds.spec import (
            compute_free_space,
            load_worlds_config,
            make_world,
            write_world_metadata,
            write_world_yaml,
       )
        from sim_gz.sdf_gen import write_sdf

        cfg_path = ws_dir / "config" / "worlds.yaml"
        cfg = load_worlds_config(cfg_path)
        spec = make_world(world_id, world_seed, config_path=cfg_path)
        free_poly = compute_free_space(spec)
        worlds_dir.mkdir(parents=True, exist_ok=True)
        write_world_yaml(spec, world_yaml_path)
        write_world_metadata(spec, worlds_dir / f"{prefix}_meta.json")
        write_ground_truth(spec, free_poly, cfg, worlds_dir, prefix)
        write_sdf(spec, free_poly, cfg, sdf_path)

    return sdf_path, world_yaml_path


def _launch_setup(context, *args, **kwargs):
    world_id = LaunchConfiguration("world_id").perform(context)
    world_seed = int(LaunchConfiguration("world_seed").perform(context))
    gui = LaunchConfiguration("gui").perform(context).lower() in ("true", "1", "yes")
    ws_dir = _resolve_workspace_dir(LaunchConfiguration("workspace_dir").perform(context))
    support_model_arg = LaunchConfiguration("support_model").perform(context).strip()
    cad_visual_raw = LaunchConfiguration("cad_visual").perform(context).strip()
    if cad_visual_raw.lower() in ("true", "1", "yes"):
        print("[gz_sim] Note: cad_visual is not available in this release (no CAD meshes included); using primitive visuals.")
    cad_visual = "false"
    video_cam = LaunchConfiguration("video_cam").perform(context).strip()
    video_cam_on = video_cam.lower() in ("true", "1", "yes")
    look = LaunchConfiguration("look").perform(context).strip()
    look_on = look.lower() in ("true", "1", "yes")
    look_open_top = LaunchConfiguration("look_open_top").perform(context).strip()
    look_open_top_on = look_open_top.lower() in ("true", "1", "yes")
    gui_config = LaunchConfiguration("gui_config").perform(context).strip()
    rover_cfg_arg = LaunchConfiguration("rover_config").perform(context).strip()
    sensors_cfg_arg = LaunchConfiguration("sensors_config").perform(context).strip()
    hw_profile_on = LaunchConfiguration("hw_profile").perform(context).lower() in ("true", "1", "yes")
    hw_enable_bias_cal = LaunchConfiguration("hw_enable_bias_cal").perform(context).lower() in ("true", "1", "yes")
    if hw_profile_on:
        look_on = False
        look_open_top_on = False
        cad_visual = "false"

    sdf_path, world_yaml_path = _ensure_world(ws_dir, world_id, world_seed)
    with world_yaml_path.open("r", encoding="utf-8") as fh:
        world_spec = yaml.safe_load(fh)
    start_x, start_y, start_yaw = [float(v) for v in world_spec["start"]]
    world_name = f"{world_id}_s{world_seed}"

    rover_cfg_path = Path(rover_cfg_arg) if rover_cfg_arg else (ws_dir / "config" / "rover.yaml")
    sensors_cfg_path = Path(sensors_cfg_arg) if sensors_cfg_arg else (ws_dir / "config" / "sensors.yaml")
    if hw_profile_on:
        hp_cfg = yaml.safe_load((ws_dir / "config" / "hw" / "sim_hw_profile.yaml").read_text(encoding="utf-8"))["hw_profile"]
        sc_raw = yaml.safe_load(sensors_cfg_path.read_text(encoding="utf-8"))
        sc_raw["rplidar_a1"]["scan_rate_nominal_hz"]["value"] = float(hp_cfg["lidar"]["scan_rate_hz"])
        sc_raw["rplidar_a1"]["samples_per_scan"]["value"] = int(hp_cfg["lidar"]["samples_per_scan"])
        sc_raw["rplidar_a1"]["range_min_m"]["value"] = float(hp_cfg["lidar"]["range_min_m"])
        sc_raw["rplidar_a1"]["range_max_m"]["value"] = float(hp_cfg["lidar"]["range_max_m"])
        sc_raw["rplidar_a1"]["range_noise_stddev_m"]["value"] = float(hp_cfg["lidar"]["range_noise_stddev_m"])
        tmp_sc_path = Path(f"/tmp/rover_hw_sensors_{os.getpid()}.yaml")
        tmp_sc_path.write_text(yaml.safe_dump(sc_raw, sort_keys=False), encoding="utf-8")
        sensors_cfg_path = tmp_sc_path
    with rover_cfg_path.open("r", encoding="utf-8") as fh:
        rover_cfg = yaml.safe_load(fh)
    spawn_z = float(rover_cfg["sim"]["spawn_z_m"]["value"])
    support_model = support_model_arg or str(rover_cfg.get("rover", {}).get("support_model", {}).get("value", "wheeled"))

    sim_gz_share = Path(get_package_share_directory("sim_gz"))

    video_cam_cfg_path = ws_dir / "config" / "video_cam.yaml"
    look_cfg_path = ws_dir / "config" / "look.yaml"
    gz_robot_xml = xacro.process_file(
        str(sim_gz_share / "urdf" / "rover_gz.urdf.xacro"),
        mappings={
            "rover_config": str(rover_cfg_path),
            "sensors_config": str(sensors_cfg_path),
            "video_cam_config": str(video_cam_cfg_path),
            "look_config": str(look_cfg_path),
            "support_model": support_model,
            "cad_visual": cad_visual,
            "video_cam": "true" if video_cam_on else "false",
            "look": "true" if look_on else "false",
        },
   ).toxml()

    launch_sdf_path = sdf_path
    if look_on:
        look_cache_dir = ws_dir / "runs" / "_look_cache"
        look_cache_dir.mkdir(parents=True, exist_ok=True)
        suffix = "_look_open.sdf" if look_open_top_on else "_look.sdf"
        launch_sdf_path = look_cache_dir / f"{world_name}{suffix}"
        make_look_cmd = [
            sys.executable,
            str(ws_dir / "tools" / "make_look_world.py"),
            str(sdf_path),
            str(launch_sdf_path),
            "--seed",
            str(world_seed),
            "--config",
            str(look_cfg_path),
            "--world-yaml",
            str(world_yaml_path),
        ]
        if look_open_top_on:
            make_look_cmd.append("--open-top")
        subprocess.run(make_look_cmd, check=True)

    ign_cmd = ["ign", "gazebo", "-r"]
    if not gui:
        ign_cmd.extend(["-s", "--headless-rendering"])
    elif gui_config:
        ign_cmd.extend(["--gui-config", gui_config])
    ign_cmd.append(str(launch_sdf_path))

    ign_gazebo = ExecuteProcess(
        cmd=ign_cmd,
        output="screen",
   )

    spawn_rover = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_rover",
        output="screen",
        arguments=[
            "-world", world_name,
            "-name", "rover",
            "-string", gz_robot_xml,
            "-x", f"{start_x:.6f}",
            "-y", f"{start_y:.6f}",
            "-z", f"{spawn_z:.6f}",
            "-Y", f"{start_yaw:.6f}",
        ],
        parameters=[{"use_sim_time": True}],
   )

    with sensors_cfg_path.open("r", encoding="utf-8") as fh:
        sensors_cfg = yaml.safe_load(fh)
    with (sim_gz_share / "config" / "bridge.yaml").open("r", encoding="utf-8") as fh:
        bridge_entries = yaml.safe_load(fh) or []
    if hw_profile_on:
        for be in bridge_entries:
            if be.get("ros_topic_name") == "/cmd_vel":
                be["ros_topic_name"] = "/sim/cmd_vel_hw"
    if support_model == "tracked_plugin":
        for be in bridge_entries:
            if be.get("gz_topic_name") == "/cmd_vel":
                be["gz_topic_name"] = "/model/rover/cmd_vel"
    for tentry in sensors_cfg.get("tof_sensors", []):
        spec_cfg = sensors_cfg.get(tentry["spec"], {})
        v_samples = int(spec_cfg.get("vertical_samples", {}).get("value", 1))
        if v_samples > 1:
            pts_topic = f"/sim/tof/{tentry['name']}_scan/points"
            bridge_entries.append(
                {
                    "ros_topic_name": pts_topic,
                    "gz_topic_name": pts_topic,
                    "ros_type_name": "sensor_msgs/msg/PointCloud2",
                    "gz_type_name": "ignition.msgs.PointCloudPacked",
                    "direction": "GZ_TO_ROS",
                }
           )
        else:
            scan_topic = f"/sim/tof/{tentry['name']}_scan"
            bridge_entries.append(
                {
                    "ros_topic_name": scan_topic,
                    "gz_topic_name": scan_topic,
                    "ros_type_name": "sensor_msgs/msg/LaserScan",
                    "gz_type_name": "ignition.msgs.LaserScan",
                    "direction": "GZ_TO_ROS",
                }
           )
    if video_cam_on and video_cam_cfg_path.is_file():
        with video_cam_cfg_path.open("r", encoding="utf-8") as fh:
            vcam_cfg = yaml.safe_load(fh)["video_cam"]
        bridge_entries.extend(
            [
                {
                    "ros_topic_name": vcam_cfg["topic"],
                    "gz_topic_name": vcam_cfg["topic"],
                    "ros_type_name": "sensor_msgs/msg/Image",
                    "gz_type_name": "ignition.msgs.Image",
                    "direction": "GZ_TO_ROS",
                },
                {
                    "ros_topic_name": vcam_cfg["camera_info_topic"],
                    "gz_topic_name": vcam_cfg["camera_info_topic"],
                    "ros_type_name": "sensor_msgs/msg/CameraInfo",
                    "gz_type_name": "ignition.msgs.CameraInfo",
                    "direction": "GZ_TO_ROS",
                },
            ]
       )
    merged_bridge_path = Path(f"/tmp/rover_gz_bridge_{os.getpid()}.yaml")
    merged_bridge_path.write_text(yaml.safe_dump(bridge_entries, sort_keys=False), encoding="utf-8")

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        output="screen",
        parameters=[
            {"config_file": str(merged_bridge_path)},
            {"use_sim_time": True},
        ],
   )

    tof_adapter = Node(
        package="sim_gz",
        executable="tof_adapter",
        name="tof_adapter",
        output="screen",
        parameters=[
            {"sensors_config": str(sensors_cfg_path)},
            {"use_sim_time": True},
        ],
   )

    gt_pose_relay = Node(
        package="sim_gz",
        executable="gt_pose_relay",
        name="gt_pose_relay",
        output="screen",
        parameters=[{"use_sim_time": True}],
   )

    sensor_cov_adapter = Node(
        package="sim_gz",
        executable="sensor_cov_adapter",
        name="sensor_cov_adapter",
        output="screen",
        parameters=[
            {"rover_config": str(rover_cfg_path)},
            {"sensors_config": str(sensors_cfg_path)},
            {"hw_profile": hw_profile_on},
            {"hw_profile_config": str(ws_dir / "config" / "hw" / "sim_hw_profile.yaml")},
            {"hw_driver_config": str(ws_dir / "config" / "hw" / "driver_hw.yaml")},
            {"hw_enable_bias_cal": hw_enable_bias_cal},
            {"use_sim_time": True},
        ],
   )

    actions = [
        ign_gazebo,
        spawn_rover,
        bridge,
        tof_adapter,
        gt_pose_relay,
        sensor_cov_adapter,
    ]
    scheduled_blocks = [
        b for b in world_spec.get("features", {}).get("blocks", []) if b.get("t_spawn") is not None
    ]
    if scheduled_blocks:
        with (ws_dir / "config" / "worlds.yaml").open("r", encoding="utf-8") as fh:
            w_cfg = yaml.safe_load(fh)
        actions.append(
            Node(
                package="sim_gz",
                executable="rockfall_spawner",
                name="rockfall_spawner",
                output="screen",
                parameters=[
                    {"world_yaml": str(world_yaml_path)},
                    {"world_name": world_name},
                    {"friction_mu": float(w_cfg["sdf"]["ground_friction_mu"])},
                    {"friction_mu2": float(w_cfg["sdf"]["ground_friction_mu2"])},
                    {"use_sim_time": True},
                ],
           )
       )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("world_id", default_value="corridor_long", description="World generator ID."),
            DeclareLaunchArgument("world_seed", default_value="1", description="World RNG seed."),
            DeclareLaunchArgument("gui", default_value="false", description="Run with Gazebo GUI (true|false)."),
            DeclareLaunchArgument("support_model", default_value="", description="Optional override for rover.support_model."),
            DeclareLaunchArgument("cad_visual", default_value="false", description="Use decimated merged CAD STL visual mesh (true|false)."),
            DeclareLaunchArgument("video_cam", default_value="false", description="Enable optional chase camera sensor on /video_cam/image_raw (true|false)."),
            DeclareLaunchArgument("look", default_value="false", description="Enable  dark mine-look world and rover headlamp (true|false)."),
            DeclareLaunchArgument("look_open_top", default_value="false", description="Remove ceiling visual in look mode for free-camera overview shots (true|false)."),
            DeclareLaunchArgument("gui_config", default_value="", description="Optional Gazebo Fortress GUI config path (passed via --gui-config when gui:=true)."),
            DeclareLaunchArgument("rover_config", default_value="", description="Optional override path for rover.yaml."),
            DeclareLaunchArgument("sensors_config", default_value="", description="Optional override path for sensors.yaml."),
            DeclareLaunchArgument("hw_profile", default_value="false", description="Enable hardware-profile sensor/drivetrain/latency degradation (default false)."),
            DeclareLaunchArgument("hw_enable_bias_cal", default_value="true", description="Enable 3s startup gyro bias estimator and zero-vel detector in hw_profile."),
            DeclareLaunchArgument("workspace_dir", default_value="", description="Optional workspace root override."),
            OpaqueFunction(function=_launch_setup),
        ]
   )
