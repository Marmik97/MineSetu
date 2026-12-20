# Hardware EKF Design and Tuning (`config/hw/ekf_hw.yaml`)

This document explains every difference between the simulation EKF (`config/ekf.yaml`) and the hardware EKF (`config/hw/ekf_hw.yaml`), why each change is required for a tracked rover with a 6-DOF BNO085 IMU, and the measured before-and-after error against ground truth in the hardware-profile simulation.

## 1. Sensor Fusion Strategy

The rover runs `robot_localization`'s `ekf_node` in `two_d_mode: true` at `30 Hz` and is the **only** node that publishes the `odom -> base_link` transform.

- **Wheel encoders (`/wheel/odom`, 50 Hz from `base_driver`)**: Fuse forward linear velocity `vx`, zero lateral velocity `vy`, and heavily inflated angular velocity `vyaw` (`stddev = 0.50 rad/s`, variance `0.25 rad^2/s^2`). Tracked skid steering over-reads yaw by `8-23%` in simulation because the belts scrub laterally during turns; inflating wheel `vyaw` variance lets the IMU gyro dominate yaw rate by more than four orders of magnitude while keeping yaw-rate observability bounded if an IMU sample drops.
- **6-DOF BNO085 IMU (`/imu/data`, 50 Hz from `base_driver`, no magnetometer)**: Fuse calibrated angular velocity `vyaw` only (`stddev = 0.004 rad/s`, variance `1.6e-5 rad^2/s^2`). Magnetometers are disabled because underground steel arches, ore, and motor currents distort magnetic heading.
- **Startup 3-second gyro-bias estimation**: `base_driver` collects 3.0 s of stationary IMU samples at boot (resetting the window if wheels move or the chassis is bumped), publishes `/imu/bias_ready` and `/imu/gyro_bias`, subtracts the measured bias from every published `/imu/data` message, and refuses `/arm` until calibration completes.
- **Stationary zero-velocity clamping (`/odom/zero_vel`)**: When wheel speed, velocity commands, and bias-corrected gyro magnitude remain below rest thresholds for `0.25 s`, `base_driver` publishes a zero-velocity `TwistWithCovarianceStamped` (`stddev = 0.001`) on `/odom/zero_vel` (`twist0`), clamping residual velocity and heading creep to zero whenever the rover pauses.
- **Odometry diagnostics (`odom_diagnostics`)**: Continuously verifies positive finite covariances on `/wheel/odom`, `/imu/data`, and `/odometry/filtered`, computes the wheel-to-gyro yaw-rate slip ratio during turns, and raises a diagnostic warning if sustained wheel-vs-gyro disagreement exceeds `0.18 rad/s`.

## 2. Parameter-by-Parameter Justification vs `config/ekf.yaml`

| Parameter | Sim (`config/ekf.yaml`) | Hardware (`config/hw/ekf_hw.yaml`) | Reason |
| --- | --- | --- | --- |
| `use_sim_time` | `true` | `false` (overridden `true` in `hw_profile` sim) | Physical Pi 5 uses wall clock; there is no `/clock` topic. |
| `sensor_timeout` | `0.10 s` | `0.15 s` | Tolerates occasional UART scheduling jitter without resetting state. |
| `transform_timeout` | `0.0 s` | `0.05 s` | Prevents spurious TF lookup drops on 4-core Pi 5 load spikes. |
| `print_diagnostics` | `false` | `true` | Surfaces covariance or rejection issues directly on `/diagnostics`. |
| `odom0_config` (`vy`) | `false` | `true` (`0.0 m/s`, `var = 1e-3`) | Constrains lateral velocity for a non-holonomic tracked chassis. |
| `odom0_nodelay`, `imu0_nodelay` | `false` | `true` | Disables Nagle delay on TCP/DDS transport for lower phase lag. |
| `odom0_twist_rejection_threshold` | *(unset)* | `4.0` (Mahalanobis) | Rejects transient encoder spikes or wheel slip bursts. |
| `imu0_twist_rejection_threshold` | *(unset)* | `3.5` (Mahalanobis) | Rejects single-sample I2C glitches on gyro Z. |
| `imu0_queue_size` | `10` | `20` | Absorbs short CPU bursts without dropping IMU samples. |
| `twist0` (`/odom/zero_vel`) | *(not present)* | Enabled (`vx`, `vy`, `vyaw`) | Eliminates stationary yaw and position creep between moves. |
| `process_noise_covariance` (`x, y, yaw`) | Default (`0.05, 0.05, 0.06`) | `0.01, 0.01, 0.015` | Tighter kinematic integration noise reduces random pose jitter. |
| `process_noise_covariance` (`vx, vy, vyaw`) | Default (`0.025, 0.025, 0.02`) | `0.08, 0.002, 0.15` | Higher velocity process noise lets EKF track rapid wheel speed and gyro yaw-rate changes without phase lag during 8 Hz SLAM scan matching; tight `vy` enforces non-holonomic tracks. |
| `initial_estimate_covariance` | Default (`1e-9` all) | `1e-6` pose, `1e-3` `vx`/`vyaw`, `1e-4` `vy` | Allows immediate convergence on the first valid encoder and gyro measurements at startup. |

## 3. Measured EKF Evidence in Hardware-Profile Simulation

Evaluated on `corridor_long_s1` with `hw_profile:=true` (`1440` ticks/rev encoder quantisation, `0.015 m/s` encoder velocity noise, `1.15x` tracked yaw over-read slip, `0.98x` linear slip, `[0.008, -0.006, 0.018] rad/s` injected BNO085 gyro bias + `0.003 rad/s` white noise, `0.10 s` command latency, `0.30 m/s` max speed, 4-core CPU pin):

| Run / Estimator | Position RMSE vs GT | Final Position Error vs GT | Yaw RMSE vs GT | Max Yaw Error vs GT | Exploration Result |
| --- | ---: | ---: | ---: | ---: | --- |
| **Before tuning**: `config/ekf.yaml`, no 3 s bias cal, no zero-vel (`hw_corridor_r1_untuned_ekf`) | `26.378 m` | `32.947 m` | `116.501 deg` | `179.986 deg` | `failed` (`cov=93.8%`, `home_err=34.218 m`, `recov=25`) |
| **After tuning**: `config/hw/ekf_hw.yaml` + 3 s bias cal + zero-vel (`hw_corridor_r2_tuned`) | **`1.096 m`** | **`0.788 m`** | **`4.898 deg`** | **`6.114 deg`** | **`done`** (`cov=93.4%`, `home_err=0.278 m`, `falls=0`, `touches=0`) |
| Raw wheel odom in Run 2 (15% skid-steer yaw over-read, uncompensated) | `13.621 m` | `28.937 m` | `61.105 deg` | `132.879 deg` | *(input to EKF only)* |

Without startup gyro-bias removal and tuned covariance weights, the `0.018 rad/s` (`~1.03 deg/s`) gyro bias rotates the `odom` frame by more than `116 deg` over a 4-minute corridor run, breaking SLAM scan matching and return-home navigation. With `config/hw/ekf_hw.yaml`, 3 s startup bias estimation, and zero-velocity clamping, EKF yaw RMSE drops **24x** (`116.5 deg -> 4.90 deg`) and EKF position RMSE drops **24x** (`26.38 m -> 1.10 m`), even while raw wheel odometry drifts by `28.9 m` / `132.9 deg` under 15% skid slip.
