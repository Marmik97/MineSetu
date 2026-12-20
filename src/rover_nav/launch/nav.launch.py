"""Nav2 bringup launch file for rover_nav (composition-enabled, switchable rpp|mppi controller)."""

import copy
import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
import yaml


def _resolve_workspace_dir(ws_arg: str) -> Path:
    if ws_arg.strip():
        return Path(ws_arg).resolve()
    env_ws = os.environ.get("ROVER_WS", "").strip()
    if env_ws:
        return Path(env_ws).resolve()
    candidates = [Path.cwd()]
    candidates.extend(Path(get_package_share_directory("rover_nav")).resolve().parents)
    for cand in candidates:
        if (cand / "config" / "rover.yaml").is_file():
            return cand
    raise FileNotFoundError("Could not locate workspace root containing config/rover.yaml; pass workspace_dir:=/path")


def _val(cfg: dict, *keys):
    cur = cfg
    for k in keys:
        cur = cur[k]
    return cur["value"] if isinstance(cur, dict) and "value" in cur else cur


def _build_resolved_nav2_params(ws_dir: Path, controller: str, use_sim_time: bool) -> str:
    with (ws_dir / "config" / "rover.yaml").open("r", encoding="utf-8") as fh:
        rover = yaml.safe_load(fh)
    with (ws_dir / "config" / "nav2.yaml").open("r", encoding="utf-8") as fh:
        nav2 = yaml.safe_load(fh)

    profiles = nav2.pop("controller_profiles", {})
    if controller not in profiles:
        raise ValueError(f"Unsupported controller '{controller}' (expected one of {sorted(profiles.keys())})")

    nav_fp = rover.get("nav", {}).get("footprint")
    if isinstance(nav_fp, list) and len(nav_fp) >= 3:
        pts_s = ", ".join(f"[{float(p[0]):.4f}, {float(p[1]):.4f}]" for p in nav_fp)
        footprint_str = f"[{pts_s}]"
    else:
        half_l = float(_val(rover, "chassis", "length_m")) / 2.0
        half_w = float(_val(rover, "chassis", "width_m")) / 2.0
        footprint_str = (
            f"[[{half_l:.3f}, {half_w:.3f}], [{half_l:.3f}, {-half_w:.3f}], "
            f"[{-half_l:.3f}, {-half_w:.3f}], [{-half_l:.3f}, {half_w:.3f}]]"
       )

    max_v = float(_val(rover, "nav", "max_linear_vel_mps"))
    min_v = float(_val(rover, "nav", "min_linear_vel_mps"))
    max_w = float(_val(rover, "nav", "max_angular_vel_radps"))
    max_aw = float(_val(rover, "nav", "max_angular_accel_radps2"))
    pad = float(_val(rover, "nav", "footprint_padding_m"))
    infl_r = float(_val(rover, "nav", "inflation_radius_m"))
    cost_scale = float(_val(rover, "nav", "cost_scaling_factor"))
    local_sz = int(_val(rover, "nav", "local_costmap_size_m"))
    local_upd = float(_val(rover, "nav", "local_costmap_update_hz"))
    local_pub = float(_val(rover, "nav", "local_costmap_publish_hz"))
    global_upd = float(_val(rover, "nav", "global_costmap_update_hz"))
    global_pub = float(_val(rover, "nav", "global_costmap_publish_hz"))
    ctrl_hz = float(_val(rover, "nav", "controller_frequency_hz"))
    mppi_batch = int(_val(rover, "nav", "mppi_batch_size"))
    mppi_steps = int(_val(rover, "nav", "mppi_time_steps"))
    plan_tol = float(_val(rover, "nav", "planner_tolerance_m"))
    goal_xy = float(_val(rover, "nav", "goal_xy_tolerance_m"))
    goal_yaw = float(_val(rover, "nav", "goal_yaw_tolerance_rad"))

    # Inject rover.yaml parameters into Nav2 config
    nav2["bt_navigator"]["ros__parameters"]["use_sim_time"] = use_sim_time
    nav2["bt_navigator_navigate_through_poses_rclcpp_node"]["ros__parameters"]["use_sim_time"] = use_sim_time
    nav2["bt_navigator_navigate_to_pose_rclcpp_node"]["ros__parameters"]["use_sim_time"] = use_sim_time

    planner_p = nav2["planner_server"]["ros__parameters"]
    planner_p["use_sim_time"] = use_sim_time
    planner_p["GridBased"]["tolerance"] = plan_tol

    ctrl_p = nav2["controller_server"]["ros__parameters"]
    ctrl_p["use_sim_time"] = use_sim_time
    ctrl_p["controller_frequency"] = ctrl_hz
    ctrl_p["general_goal_checker"]["xy_goal_tolerance"] = goal_xy
    ctrl_p["general_goal_checker"]["yaw_goal_tolerance"] = goal_yaw

    fp = copy.deepcopy(profiles[controller])
    if controller == "rpp":
        fp["rotate_to_heading_angular_vel"] = max_w
        fp["max_angular_accel"] = max_aw
        fp["desired_linear_vel"] = max_v
        fp["cost_scaling_dist"] = infl_r
        fp["inflation_cost_scaling_factor"] = cost_scale
    elif controller == "mppi":
        fp["batch_size"] = mppi_batch
        fp["time_steps"] = mppi_steps
        fp["model_dt"] = round(1.0 / ctrl_hz, 4)
        fp["vx_max"] = max_v
        fp["vx_min"] = min_v
        fp["wz_max"] = max_w
        if "CostCritic" in fp:
            fp["CostCritic"]["inflation_radius"] = infl_r
            fp["CostCritic"]["cost_scaling_factor"] = cost_scale
    ctrl_p["FollowPath"] = fp

    lc_p = nav2["local_costmap"]["local_costmap"]["ros__parameters"]
    lc_p["use_sim_time"] = use_sim_time
    lc_p["update_frequency"] = local_upd
    lc_p["publish_frequency"] = local_pub
    lc_p["width"] = local_sz
    lc_p["height"] = local_sz
    lc_p["footprint"] = footprint_str
    lc_p["footprint_padding"] = pad
    lc_p["inflation_layer"]["inflation_radius"] = infl_r
    lc_p["inflation_layer"]["cost_scaling_factor"] = cost_scale

    gc_p = nav2["global_costmap"]["global_costmap"]["ros__parameters"]
    gc_p["use_sim_time"] = use_sim_time
    gc_p["update_frequency"] = global_upd
    gc_p["publish_frequency"] = global_pub
    gc_p["footprint"] = footprint_str
    gc_p["footprint_padding"] = pad
    gc_p["inflation_layer"]["inflation_radius"] = infl_r
    gc_p["inflation_layer"]["cost_scaling_factor"] = cost_scale

    beh_p = nav2["behavior_server"]["ros__parameters"]
    beh_p["use_sim_time"] = use_sim_time
    beh_p["max_rotational_vel"] = max_w
    beh_p["rotational_acc_lim"] = max_aw

    fd, tmp_path = tempfile.mkstemp(prefix=f"rover_nav2_{controller}_", suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as out:
        yaml.safe_dump(nav2, out, sort_keys=False)
    return tmp_path


def _build_hw_profile_nav2_params(ws_dir: Path, controller: str, use_sim_time: bool) -> str:
    with (ws_dir / "config" / "hw" / "nav2_hw.yaml").open("r", encoding="utf-8") as fh:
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
    fd, tmp_path = tempfile.mkstemp(prefix=f"rover_hw_sim_nav2_{controller}_", suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as out:
        yaml.safe_dump(nav2, out, sort_keys=False)
    return tmp_path


def _build_hw_profile_cliff_cfg(ws_dir: Path, use_sim_time: bool) -> str:
    cliff = yaml.safe_load((ws_dir / "config" / "hw" / "cliff_guard_hw.yaml").read_text(encoding="utf-8"))
    if use_sim_time:
        cliff["velocity_guard"]["cmd_vel_out_topic"] = "/cmd_vel"
    fd, tmp_path = tempfile.mkstemp(prefix="rover_hw_sim_cliff_", suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as out:
        yaml.safe_dump(cliff, out, sort_keys=False)
    return tmp_path


def _launch_setup(context, *args, **kwargs):
    controller = LaunchConfiguration("controller").perform(context).strip().lower()
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() in ("true", "1", "yes")
    use_composition = LaunchConfiguration("use_composition").perform(context).lower() in ("true", "1", "yes")
    cliff_guard = LaunchConfiguration("cliff_guard").perform(context).lower() in ("true", "1", "yes")
    explore = LaunchConfiguration("explore").perform(context).lower() in ("true", "1", "yes")
    hw_profile = LaunchConfiguration("hw_profile").perform(context).lower() in ("true", "1", "yes")
    ws_dir = _resolve_workspace_dir(LaunchConfiguration("workspace_dir").perform(context))

    cpu_prefix = None
    if hw_profile:
        hp = yaml.safe_load((ws_dir / "config" / "hw" / "sim_hw_profile.yaml").read_text(encoding="utf-8"))["hw_profile"]
        cpu_prefix = f"taskset -c {hp.get('cpu_affinity_cores', '0-3')}"
        params_file = _build_hw_profile_nav2_params(ws_dir, controller, use_sim_time)
        cliff_cfg_file = _build_hw_profile_cliff_cfg(ws_dir, use_sim_time)
        explore_cfg_file = str(ws_dir / "config" / "hw" / "explore_hw.yaml")
    else:
        params_file = _build_resolved_nav2_params(ws_dir, controller, use_sim_time)
        cliff_cfg_file = str(ws_dir / "config" / "cliff_guard.yaml")
        explore_cfg_file = str(ws_dir / "config" / "explore.yaml")
    lifecycle_nodes = [
        "controller_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
    ]
    cmd_vel_remap = [("cmd_vel", "/cmd_vel_in")]

    guard_nodes = []
    if cliff_guard:
        guard_nodes.extend(
            [
                Node(
                    package="rover_nav",
                    executable="cliff_detector",
                    name="cliff_detector",
                    output="screen",
                    prefix=cpu_prefix,
                    parameters=[{"config_file": cliff_cfg_file, "use_sim_time": use_sim_time}],
               ),
                Node(
                    package="rover_nav",
                    executable="velocity_guard",
                    name="velocity_guard",
                    output="screen",
                    prefix=cpu_prefix,
                    parameters=[{"config_file": cliff_cfg_file, "use_sim_time": use_sim_time}],
               ),
            ]
       )
    if explore:
        guard_nodes.append(
            Node(
                package="rover_nav",
                executable="frontier_explorer",
                name="frontier_explorer",
                output="screen",
                prefix=cpu_prefix,
                parameters=[{"config_file": explore_cfg_file, "use_sim_time": use_sim_time}],
           )
       )

    if use_composition:
        container = ComposableNodeContainer(
            name="nav2_container",
            namespace="",
            package="rclcpp_components",
            executable="component_container_isolated",
            output="screen",
            prefix=cpu_prefix,
            parameters=[params_file, {"use_sim_time": use_sim_time}],
            composable_node_descriptions=[
                ComposableNode(
                    package="nav2_controller",
                    plugin="nav2_controller::ControllerServer",
                    name="controller_server",
                    parameters=[params_file],
                    remappings=cmd_vel_remap,
               ),
                ComposableNode(
                    package="nav2_planner",
                    plugin="nav2_planner::PlannerServer",
                    name="planner_server",
                    parameters=[params_file],
               ),
                ComposableNode(
                    package="nav2_behaviors",
                    plugin="behavior_server::BehaviorServer",
                    name="behavior_server",
                    parameters=[params_file],
                    remappings=cmd_vel_remap,
               ),
                ComposableNode(
                    package="nav2_bt_navigator",
                    plugin="nav2_bt_navigator::BtNavigator",
                    name="bt_navigator",
                    parameters=[params_file],
               ),
                ComposableNode(
                    package="nav2_lifecycle_manager",
                    plugin="nav2_lifecycle_manager::LifecycleManager",
                    name="lifecycle_manager_navigation",
                    parameters=[
                        {
                            "use_sim_time": use_sim_time,
                            "autostart": True,
                            "node_names": lifecycle_nodes,
                        }
                    ],
               ),
            ],
       )
        return [container, *guard_nodes]

    return [
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            prefix=cpu_prefix,
            parameters=[params_file],
            remappings=cmd_vel_remap,
       ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            prefix=cpu_prefix,
            parameters=[params_file],
       ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            prefix=cpu_prefix,
            parameters=[params_file],
            remappings=cmd_vel_remap,
       ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            prefix=cpu_prefix,
            parameters=[params_file],
       ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            prefix=cpu_prefix,
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "autostart": True,
                    "node_names": lifecycle_nodes,
                }
            ],
       ),
        *guard_nodes,
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("controller", default_value="rpp", description="Nav2 controller plugin profile (rpp|mppi)."),
            DeclareLaunchArgument("use_sim_time", default_value="true", description="Use /clock simulation time."),
            DeclareLaunchArgument("use_composition", default_value="true", description="Run Nav2 nodes in a single component_container_isolated."),
            DeclareLaunchArgument("cliff_guard", default_value="true", description="Enable downward-ToF cliff detector and independent velocity_guard."),
            DeclareLaunchArgument("explore", default_value="false", description="Enable autonomous frontier_explorer node (true|false)."),
            DeclareLaunchArgument("video_cam", default_value="false", description="Optional chase camera flag (passthrough; handled by sim backend)."),
            DeclareLaunchArgument("look", default_value="false", description="Optional  mine-look flag (passthrough; handled by sim backend)."),
            DeclareLaunchArgument("look_open_top", default_value="false", description="Optional  open-top look flag (passthrough; handled by sim backend)."),
            DeclareLaunchArgument("hw_profile", default_value="false", description="Use config/hw/* Nav2/explore/cliff configs and 4-core CPU pinning (default false)."),
            DeclareLaunchArgument("workspace_dir", default_value="", description="Optional workspace root override."),
            OpaqueFunction(function=_launch_setup),
        ]
   )
