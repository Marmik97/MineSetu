# Hardware-Profile Simulation Tuning

This document records the simulation runs used to tune the hardware configs (`config/hw/nav2_hw.yaml`, `config/hw/slam_hw.yaml`, `config/hw/explore_hw.yaml`, `config/hw/ekf_hw.yaml`).

None of these configs have run on the physical rover yet. All numbers below are measured in Gazebo Fortress with `hw_profile:=true`.

## Hardware-Profile Simulation Settings

When `hw_profile:=true` is passed to the launch stack (`--hw-profile` in `tools/explore_test.py`), the simulator applies hardware-like limits and sensor degradation while leaving the default simulation untouched:

- LiDAR: 8 Hz scan rate, 1080 samples per revolution, 0.15 m to 12.0 m range, 0.02 m Gaussian range noise.
- Speed limit: 0.30 m/s maximum linear speed, 0.65 rad/s maximum angular speed.
- Wheel odometry: 0.002 m/s linear quantization, 0.015 m/s Gaussian velocity noise, 1.15x angular velocity scale (15% tracked skid over-read).
- IMU gyro: 0.008 rad/s Gaussian noise plus 0.015 rad/s constant Z bias (estimated and removed during the 3 s startup calibration when enabled).
- Command latency: 0.10 s FIFO delay on `/cmd_vel_safe`.
- CPU pin: Nav2, SLAM, EKF, explorer, cliff guard, and diagnostics nodes pinned to 4 CPU cores (`taskset -c 0-3`).
- Explorer watchdog: `progress_watchdog_enabled: true` (60 s / 0.30 m movement check, 10 s action cancel escalation, lifecycle reset fallback).

## Targets

Per world:

- Coverage: >= 85%
- Return-home error: <= 0.50 m
- Falls: 0
- Touches: 0
- No wedge (robot finishes cleanly or returns home)

## Tuning Runs

### World: `corridor_long_s1`

| Run | Change | Reason | Result |
| --- | --- | --- | --- |
| 1 | Baseline hardware profile with default `config/ekf.yaml` and startup gyro-bias calibration disabled (`--hw-no-bias-cal`). | Measure the effect of 15% tracked yaw over-read and uncompensated 0.015 rad/s gyro bias before tuning. | Failed (`state=failed`). Coverage 93.8%, return-home error 34.218 m, falls 0, touches 0, 25 recoveries, path 36.7 m, sim time 259.0 s, RTF 0.924. EKF vs GT: pos RMSE 26.378 m, yaw RMSE 116.501 deg, yaw max 179.986 deg. |
| 2 | Switched to `config/hw/ekf_hw.yaml` (wheel `vyaw` dropped, IMU `vyaw` variance 0.002, startup 3 s gyro-bias removal enabled), `config/hw/nav2_hw.yaml` (0.30 m/s max, RPP controller tuned for lower speed), `config/hw/slam_hw.yaml` (8 Hz scan throttle, 0.20 m min travel), `config/hw/explore_hw.yaml` (progress watchdog on). | Eliminate wheel-skid yaw corruption and gyro drift, and match planner/SLAM tolerances to 0.30 m/s and 8 Hz LiDAR. | Passed all targets (`state=done`). Coverage 93.4%, return-home error 0.278 m, falls 0, touches 0, 21 recoveries, path 68.1 m, sim time 323.0 s, RTF 0.919, max map error 1.994 m, no wedge. EKF vs GT: pos RMSE 1.096 m, pos final 0.788 m, yaw RMSE 4.898 deg, yaw max 6.114 deg. |

### World: `mine_combined_video_s1`

| Run | Change | Reason | Result |
| --- | --- | --- | --- |
| 1 | Final `config/hw/*` settings from `corridor_long_s1` Run 2 (`ekf_hw.yaml`, `nav2_hw.yaml`, `slam_hw.yaml`, `explore_hw.yaml`). | Validate the tuned hardware configs on the multi-branch mine world with cliffs and obstacles. | Passed all targets (`state=done`). Coverage 91.8%, return-home error 0.266 m, falls 0, touches 0, 0 recoveries, 32 goals, 0 blacklisted, path 154.3 m, sim time 558.0 s, RTF 0.886, max map error 0.383 m, no wedge. EKF vs GT: pos RMSE 4.064 m, pos final 9.840 m, yaw RMSE 12.077 deg, yaw max 21.972 deg. |

## EKF vs Wheel Odometry Summary

| World / Run | Wheel Odom Pos RMSE (m) | Wheel Odom Yaw RMSE (deg) | EKF Pos RMSE (m) | EKF Yaw RMSE (deg) | EKF Yaw Max (deg) |
| --- | --- | --- | --- | --- | --- |
| `corridor_long_s1` Run 1 (untuned EKF, no bias cal) | 0.570 | 38.422 | 26.378 | 116.501 | 179.986 |
| `corridor_long_s1` Run 2 (tuned `ekf_hw.yaml`) | 13.621 | 61.105 | 1.096 | 4.898 | 6.114 |
| `mine_combined_video_s1` Run 1 (tuned `ekf_hw.yaml`) | 23.928 | 60.238 | 4.064 | 12.077 | 21.972 |

Notes:
- In Run 2 and mine Run 1, the robot drove much farther (68.1 m and 154.3 m) with many turns, so raw wheel odometry accumulated 60+ deg yaw RMSE from the 15% skid over-read.
- Dropping wheel `vyaw` and calibrating the gyro bias at startup cut EKF yaw RMSE by 24x on `corridor_long_s1` (from 116.5 deg to 4.9 deg) and kept SLAM map-frame return-home error under 0.28 m in both worlds.

## Per-Node CPU and Memory Under 4-Core Pin

Measured on the development laptop (Intel Core i5-13450HX, pinned to 4 cores via `taskset -c 0-3`) during the final runs:

| Node | `corridor_long_s1` Mean / Max CPU% | `corridor_long_s1` Mean / Max RSS (MB) | `mine_combined_video_s1` Mean / Max CPU% | `mine_combined_video_s1` Mean / Max RSS (MB) |
| --- | --- | --- | --- | --- |
| `slam_toolbox` | 10.94% / 25.99% | 44.9 / 55.6 | 12.53% / 29.95% | 54.5 / 74.7 |
| `nav2_container` | 25.55% / 27.50% | 59.7 / 64.6 | 26.93% / 31.00% | 69.4 / 85.5 |
| `ekf_node` | 9.62% / 10.50% | 21.4 / 21.8 | 9.32% / 10.50% | 22.0 / 22.7 |
| `frontier_explorer` | 53.24% / 55.00% | 85.7 / 87.4 | 54.88% / 57.49% | 95.6 / 108.0 |
| `cliff_detector` | 49.97% / 51.98% | 57.0 / 57.4 | 50.74% / 53.50% | 57.3 / 58.0 |
| `velocity_guard` | 42.21% / 44.00% | 54.7 / 55.1 | 42.38% / 44.97% | 55.0 / 55.7 |
| `scan_mask_node` | 33.67% / 35.50% | 54.5 / 55.0 | 33.46% / 35.50% | 55.0 / 55.7 |
| `odom_diagnostics` | 43.95% / 45.98% | 56.5 / 56.9 | 45.42% / 48.00% | 56.9 / 57.6 |

### What This Implies for Raspberry Pi 5

1. **Per-core speed difference:** The Raspberry Pi 5 (quad-core Cortex-A76 at 2.4 GHz) has roughly 2.0x to 2.5x lower single-core throughput than the laptop CPU used here.
2. **C++ core load:** On the laptop, `slam_toolbox` + `nav2_container` + `ekf_node` used ~46% to 49% of one core combined (mean). Scaled by 2.5x, they are expected to use ~115% to 125% total CPU on the Pi 5, which is ~30% average across its 4 cores, leaving headroom at 0.30 m/s and 8 Hz LiDAR.
3. **Why Python nodes look high in simulation:** In Gazebo, `/clock` is published at 1000 Hz (`use_sim_time:=true`), waking every `rclpy` node 1000 times per second. On the real Pi 5 (`use_sim_time:=false`), there is no `/clock` topic; the Python nodes (`frontier_explorer`, `cliff_detector`, `velocity_guard`, `odom_diagnostics`, `base_driver`, `gas_adapter`) only wake at sensor rates (2 to 50 Hz) and will use far less CPU than shown in the simulation table.
4. **Memory:** Total RSS of the entire navigation stack is under 550 MB, well within the Pi 5's 8 GB RAM.
5. **Thermal check on real hardware:** Actual Pi 5 CPU% and thermal throttling must still be measured on the physical board with `htop` and `vcgencmd measure_temp` during a real bringup run.
