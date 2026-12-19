# System Architecture

The simulation is split into two layers: a simulator backend (`sim_gz`) and a simulator-agnostic autonomy stack (`rover_nav`, `rover_gas`, `rover_bringup`). The interface between them is defined in `config/contract.yaml`.

## Ground Truth Rule

Ground truth (`/ground_truth/pose` and `/ground_truth/map`) is used **only** by offline scoring and test harnesses (`tools/nav_test.py`, `tools/explore_test.py`, `tools/score_map.py`, `tools/score_gas.py`). No navigation, mapping, safety, or gas-alarm node ever subscribes to ground truth.

## Coordinate Frames

All frames follow ROS REP-103 (`+x` forward, `+y` left, `+z` up):

- `map -> odom -> base_link`
- `base_link` sits at the ground contact plane under the track-center midpoint.
- Sensor frames attached to `base_link`:
  - `lidar_link` (2D LiDAR at `z = 0.25 m`)
  - `imu_link` (6-axis IMU)
  - `tof_fwd_left_link`, `tof_fwd_center_link`, `tof_fwd_right_link` (forward ToF array)
  - `tof_cliff_left_link`, `tof_cliff_right_link` (downward cliff ToF pair)
  - `camera_link` / `camera_optical_frame` (onboard camera)
  - `gas_cluster_link`, `temp_link` (on-deck gas and temperature sampling points)
  - `video_cam_link` (optional chase camera when `video_cam:=true`)

## Nodes and Topics

```text
+-------------------------------------------------------------------+
| Gazebo Fortress (sim_gz)                                          |
|  - DiffDrive + 6-wheel-per-side track collision                   |
|  - 2D gpu_lidar -> /scan_raw        - IMU -> /imu/data            |
|  - 5x ToF cones -> /tof/*           - Camera -> /camera/image_raw |
|  - GT odom -> gt_pose_relay -> /ground_truth/pose (scoring only)  |
+-------------------------------------------------------------------+
          |                    |                      |
          v                    v                      v
  /scan_raw, /tof/*     /wheel/odom, /imu/data   /ground_truth/pose
          |                    |                      | (gas_sim_node
          v                    v                      |  samples analytic
  [scan_mask_node]     [ekf_node (30 Hz)]             |  field at 3D link)
    -> /scan             -> TF: odom->base_link       v
          |              -> /odometry/filtered   [gas_sim_node]
          v                                        -> /gas/mq4_v, mq7_v,
  [slam_toolbox]                                      mq136_v, ao03_ma,
    -> TF: map->odom                                  temp, flags, map/*
    -> /map
          |
          +----------------------+
          v                      v
  [frontier_explorer]    [cliff_detector]
    -> Nav2 goals          -> /cliff_points, /cliff_detected
          |                      |
          v                      v
  [Nav2 Stack] ------> /cmd_vel_in ------> [velocity_guard] ---> /cmd_vel
```

Key contract topics:

- `/scan` (`sensor_msgs/LaserScan`, 6 Hz): masked 360-degree laser scan.
- `/wheel/odom` (`nav_msgs/Odometry`, 50 Hz) and `/imu/data` (`sensor_msgs/Imu`, 100 Hz): fused by `ekf_node` into `odom -> base_link`.
- `/tof/cliff_left`, `/tof/cliff_right` (`sensor_msgs/Range`, 20 Hz): downward rangefinders for pit detection.
- `/map` (`nav_msgs/OccupancyGrid`): live SLAM map used by Nav2 and `frontier_explorer`.
- `/cmd_vel_in` -> `velocity_guard` -> `/cmd_vel` (`geometry_msgs/Twist`, 20 Hz): safety-filtered drive command.
- `/gas/flags` (`std_msgs/String`, JSON) and `/gas/map/{ch4,co,h2s,o2}` (`nav_msgs/OccupancyGrid`): screening flags and hazard maps.
