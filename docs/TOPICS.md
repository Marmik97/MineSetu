# Topics, Services, and Frames (Simulation vs Hardware)

The hardware stack preserves the simulation contract (`config/contract.yaml`) so `slam_toolbox`, `robot_localization`, Nav2, `cliff_detector`, `velocity_guard`, `frontier_explorer`, and `gas_hud.py` run unchanged without ground truth.

## 1. TF Frame Tree

Both simulation and hardware use ROS REP-103 (`+x` forward, `+y` left, `+z` up):

```text
map  --(slam_toolbox)-->  odom  --(ekf_filter_node)-->  base_link
                                                          |-- lidar_link  --(static yaw offset)-->  laser
                                                          |-- imu_link
                                                          |-- tof_cliff_left_link
                                                          |-- tof_cliff_right_link
                                                          |-- tof_fwd_left_link
                                                          |-- tof_fwd_right_link
                                                          |-- camera_link --> camera_optical_frame
                                                          |-- gas_cluster_link
                                                          `-- temp_link
```

Note: `base_driver` **never** broadcasts `odom -> base_link` TF; only `ekf_filter_node` publishes that transform.

## 2. Sensor and Odometry Topics

| Purpose | Simulation Topic | Hardware Topic | ROS 2 Message Type | Frame | Nominal Rate | Producer on Hardware |
| --- | --- | --- | --- | --- | ---: | --- |
| Raw LiDAR scan | `/scan_raw` | `/scan_raw` | `sensor_msgs/msg/LaserScan` | `laser` (`lidar_link` in sim) | 8 Hz | `sllidar_node` (remapped `scan -> /scan_raw`) |
| Masked LiDAR scan | `/scan` | `/scan` | `sensor_msgs/msg/LaserScan` | `laser` (`lidar_link` in sim) | 8 Hz | `scan_mask_node` |
| Wheel odometry | `/wheel/odom` | `/odom` and `/wheel/odom` | `nav_msgs/msg/Odometry` | `odom -> base_link` | 50 Hz | `base_driver` (no TF) |
| Zero-velocity clamp | `/odom/zero_vel` (`hw_profile`) | `/odom/zero_vel` | `geometry_msgs/msg/TwistWithCovarianceStamped` | `base_link` | 50 Hz (at rest) | `base_driver` stationary detector |
| Bias-corrected IMU | `/imu/data` | `/imu/data` | `sensor_msgs/msg/Imu` | `imu_link` | 50 Hz | `base_driver` |
| Gyro-bias ready flag | `/imu/bias_ready` (`hw_profile`) | `/imu/bias_ready` | `std_msgs/msg/Bool` | n/a | Latched | `base_driver` |
| Gyro-bias vector | `/imu/gyro_bias` (`hw_profile`) | `/imu/gyro_bias` | `geometry_msgs/msg/Vector3Stamped` | `imu_link` | Latched | `base_driver` |
| Filtered EKF odom | `/odometry/filtered` | `/odometry/filtered` | `nav_msgs/msg/Odometry` | `odom -> base_link` | 30 Hz | `ekf_filter_node` |
| Odom/EKF diagnostics | `/odom/diagnostics` (`hw_profile`) | `/odom/diagnostics` | `std_msgs/msg/String` (JSON) | n/a | 2 Hz | `odom_diagnostics` |
| Battery telemetry | *(none in sim)* | `/battery` | `sensor_msgs/msg/BatteryState` | `base_link` | 50 Hz | `base_driver` |
| Downward cliff ToF | `/tof/cliff_left`, `/tof/cliff_right` | `/tof/cliff_left`, `/tof/cliff_right` | `sensor_msgs/msg/Range` | `tof_cliff_{left,right}_link` | 20 Hz | `base_driver` (Board B VL53L1X) |
| Forward low ToF | `/tof/fwd_left`, `/tof/fwd_right` *(plus center/corner placeholders in sim)* | `/tof/fwd_left`, `/tof/fwd_right` | `sensor_msgs/msg/Range` | `tof_fwd_{left,right}_link` | 20 Hz | `base_driver` (Board B VL53L1X) |
| Camera stream | `/camera/image_raw`, `/camera/camera_info` | `/camera/image_raw`, `/camera/camera_info` (`camera:=true`) | `sensor_msgs/msg/Image`, `CameraInfo` | `camera_optical_frame` | 30 Hz | `v4l2_camera_node` |
| Simulation clock | `/clock` | *(not present on hardware)* | `rosgraph_msgs/msg/Clock` | n/a | 1000 Hz (sim) | Gazebo only |
| Ground truth | `/ground_truth/pose` (scoring only) | *(never present on hardware)* | `geometry_msgs/msg/PoseStamped` | `map` | 50 Hz (sim) | Gazebo scoring only |

## 3. Command, Navigation, Safety, and Gas Topics

| Purpose | Simulation Topic | Hardware Topic | ROS 2 Message Type | Producer -> Consumer |
| --- | --- | --- | --- | --- |
| Pre-safety command | `/cmd_vel_in` | `/cmd_vel_in` | `geometry_msgs/msg/Twist` | Nav2 -> `velocity_guard` |
| Post-safety command | `/cmd_vel` | `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | `velocity_guard` (or `jog.py`) -> `base_driver` |
| Cliff flag & distance | `/cliff_detected`, `/cliff_distance` | `/cliff_detected`, `/cliff_distance` | `std_msgs/msg/Bool`, `Float32` | `cliff_detector` -> `velocity_guard` |
| Cliff obstacle cloud | `/cliff_points` | `/cliff_points` | `sensor_msgs/msg/PointCloud2` | `cliff_detector` -> Nav2 `cliff_layer` |
| SLAM occupancy map | `/map` | `/map` | `nav_msgs/msg/OccupancyGrid` | `slam_toolbox` -> Nav2, `frontier_explorer` |
| Exploration state | `/exploration/state`, `/exploration/stats` | `/exploration/state`, `/exploration/stats` | `std_msgs/msg/String` | `frontier_explorer` |
| Board B raw ADC frame | *(none in sim)* | `/hw/gas_raw`, `/hw/adc/{mq4,mq7,mq136,ao03}_mv` | `std_msgs/msg/String`, `Float32` | `base_driver` -> `gas_adapter`, calibration tools |
| Ambient temperature | `/gas/temp` | `/gas/temp` | `sensor_msgs/msg/Temperature` | `base_driver` (MCP9808, `temp_link`) |
| Reconstructed sensor outputs | `/gas/mq4_v`, `/gas/mq7_v`, `/gas/mq136_v`, `/gas/ao03_ma` | `/gas/mq4_v`, `/gas/mq7_v`, `/gas/mq136_v`, `/gas/ao03_ma` | `std_msgs/msg/Float32` | `gas_adapter` (`gas_sim_node` in sim) |
| Per-species reading | *(CSV/JSON in sim)* | `/gas/readings/{ch4,co,h2s,o2}` | `rover_interfaces/msg/GasReading` | `gas_adapter` |
| Screening flags JSON | `/gas/flags` | `/gas/flags` | `std_msgs/msg/String` (JSON) | `gas_adapter` (`gas_sim_node` in sim) |
| Hazard severity maps | `/gas/map/{ch4,co,h2s,o2}` | `/gas/map/{ch4,co,h2s,o2}` | `nav_msgs/msg/OccupancyGrid` | `gas_adapter` using `map -> base_link` TF |
| Hardware link metrics | *(none in sim)* | `/hw/link_metrics`, `/hw/enc_raw`, `/diagnostics`, `/events` | `String`, `DiagnosticArray`, `Event` | `base_driver`, `odom_diagnostics` |

## 4. Hardware Services

| Service Name | Type | Description |
| --- | --- | --- |
| `/arm` | `std_srvs/srv/SetBool` | `data: true` arms Board A motors (requires active heartbeat, finished 3 s gyro-bias calibration, and zero hardware faults; also clears software estop latch). `data: false` disarms immediately. |
| `/estop` | `std_srvs/srv/Trigger` | Immediate software emergency stop; zeroes PWM and latches Board A off until re-armed via `/arm`. |
| `/gas/calibrate_baseline` | `std_srvs/srv/Trigger` | Updates clean-air `R0` (MQ-4, MQ-7, MQ-136) and `20.9%` O2 reference current (AO-03) from recent warmed-up samples. |
