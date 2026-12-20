# MineSetu Hardware Stack

This branch (`hardware`) holds the ROS 2 Humble software that runs on the Raspberry Pi 5 inside the tracked rover, along with calibration tools, Docker setup scripts, and the hardware-profile simulation used to tune the navigation stack.

Nothing in this branch has run on the physical rover yet. See the status table below for what has been tested in simulation or with a software stand-in for the microcontroller boards.

## What Runs on the Robot

- **Raspberry Pi 5 (8 GB, ROS 2 Humble, `ROS_DOMAIN_ID=8`):** runs the base UART driver, gas sensor adapter, robot state publisher, EKF, SLAM, Nav2, frontier explorer, cliff detector, velocity guard, odometry diagnostics, and LiDAR driver.
- **ESP32-S3 Board A (Motion, `/dev/rover_motion`, 921600 baud):** reads optical quadrature encoders and a BNO085 6-DOF IMU, runs closed-loop wheel speed control, drives two tracked channels through an MDDS5 motor driver (20 kHz PWM + DIR), and enforces a 250 ms hardware watchdog. Firmware lives on branch `firmware-cad` under `firmware/board_a_motion`.
- **ESP32-S3 Board B (Sensing, `/dev/rover_sense`, 921600 baud):** samples four gas sensors (MQ-4, MQ-7, MQ-136, AO-03 O2), an MCP9808 temperature sensor, and four VL53L1X time-of-flight range sensors (two downward cliff sensors, two forward obstacle sensors). Firmware lives on branch `firmware-cad` under `firmware/board_b_sense`.
- **2D LiDAR (`/dev/ttyUSB0`, 115200 baud):** RPLIDAR A1 class via `sllidar_ros2`, publishing `/scan` at 8 Hz (0.15 m to 12 m).
- **No gamepad or teleop:** the rover is autonomous-only. A wheels-off-ground bench jog tool (`tools/jog.py`) exists strictly for wiring verification.

## How Autonomous Navigation Works

For a longer explanation, see [docs/NAVIGATION_THEORY.md](docs/NAVIGATION_THEORY.md).

1. **Sensing:** The spinning LiDAR measures distances to walls and rocks around the rover. Four laser rangefinders watch the ground in front of the tracks for drop-offs and close obstacles. Wheel encoders count track rotation. The IMU measures how fast the rover turns. Gas sensors screen the air for methane, CO, H2S, and low oxygen.
2. **Knowing where it is:** Tracked robots skid when they turn, so wheel counts alone overestimate turning by 8% to 23%. An Extended Kalman Filter (EKF) combines forward speed from the wheels with turning speed from the IMU gyro. At startup, the rover sits still for 3 seconds to measure and subtract the gyro's zero-offset bias.
3. **Building a map:** SLAM (`slam_toolbox`) matches each new LiDAR scan against the map built so far, correcting small position drift and closing loops when the rover revisits a tunnel.
4. **Picking where to explore:** The frontier explorer finds the borders between known free space and unknown space on the map. It scores reachable frontiers and sends the best one to Nav2. If the rover gets stuck, a 3-tier progress watchdog cancels the goal, blacklists the frontier, clears stuck recovery actions, and resets navigation if needed.
5. **Avoiding edges and obstacles:** Nav2 plans curved paths that keep the rover's footprint clear of walls. Separately, the cliff detector watches the two downward rangefinders for sudden drop-offs. If a drop-off appears, the velocity guard overrides Nav2 and stops or backs away from the edge.
6. **Coming home:** Once no reachable frontiers remain (or a stop/return trigger fires), the explorer sends a goal back to the starting pose `(0, 0)` on the SLAM map.

## System Diagram

```
  +-------------------+       UART 921600        +------------------------+
  | ESP32-S3 Board A  |<------------------------>|   rover_hw_driver      |
  | Encoders, BNO085, |    /dev/rover_motion     |  base_driver_node      |
  | MDDS5 PWM + DIR   |                          |  (arm, e-stop, ramp)   |
  +-------------------+                          +-----------+------------+
                                                             |
  +-------------------+       UART 921600                    | /wheel/odom, /imu/data,
  | ESP32-S3 Board B  |<------------------------>|           | /tof/*, /gas/raw/*
  | MQ-4/7/136, AO-03,|    /dev/rover_sense      |           v
  | MCP9808, 4x ToF   |                          |  +------------------+   +------------------+
  +-------------------+                          |  | gas_adapter_node |   | ekf_node         |
                                                 |  +--------+---------+   +--------+---------+
  +-------------------+       USB 115200         |           |                      |
  | RPLIDAR A1        |<------------------------>|  /gas/*   v             /odom    v
  | sllidar_ros2      |      /dev/ttyUSB0        |  +------------------+   +------------------+
  +-------------------+                          |  | rover_gas        |   | slam_toolbox     |
        | /scan                                  |  +------------------+   +--------+---------+
        +----------------------------------------+                                  | /map
                                                 |  +------------------+            v
                                                 |  | cliff_detector + |   +------------------+
                                                 |  | velocity_guard   |<--| Nav2 + frontier  |
                                                 |  +--------+---------+   | explorer         |
                                                 |           |             +------------------+
                                                 |           v /cmd_vel_safe -> base_driver
```

## Quick Start

### 1. Run the Laptop Software Stand-In Demo (No Hardware Needed)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=80 ros2 run rover_hw_driver fake_mcu --demo --duration-s 10.0
```

### 2. Run the Hardware-Profile Simulation

```bash
./tools/view3d.sh --world corridor_long_s1 --hw-profile
```

### 3. Run on Raspberry Pi 5

Follow [docs/HARDWARE_BRINGUP.md](docs/HARDWARE_BRINGUP.md) first (wheels off the ground, physical e-stop in reach):

```bash
sudo ./scripts/pi_setup.sh
./scripts/pi_run.sh lidar:=true nav:=false explore:=false
```

Note on Docker: `Dockerfile` and `docker-compose.yml` target `linux/arm64` on the Pi 5. The arm64 Docker build was **not** tested on the x86_64 development laptop.

## Documentation

- [docs/HARDWARE_BRINGUP.md](docs/HARDWARE_BRINGUP.md) — step-by-step first power-up (wheels off ground first).
- [docs/CALIBRATION.md](docs/CALIBRATION.md) — every assumed value and how to measure it.
- [docs/MCU_PROTOCOL.md](docs/MCU_PROTOCOL.md) — versioned binary UART protocol specification.
- [docs/EKF.md](docs/EKF.md) — EKF tuning rationale, gyro-bias calibration, and diagnostics.
- [docs/HW_TUNING.md](docs/HW_TUNING.md) — hardware-profile simulation tuning runs and CPU/memory measurements.
- [docs/TOPICS.md](docs/TOPICS.md) — topic and service map (simulation vs hardware).
- [docs/SAFETY.md](docs/SAFETY.md) — e-stop, arming, watchdogs, cliff guard, and gas screening caveats.
- [docs/NAVIGATION_THEORY.md](docs/NAVIGATION_THEORY.md) — plain-language guide to SLAM, EKF, Nav2, and frontier exploration.
- [docs/COMMANDS_H2.md](docs/COMMANDS_H2.md) — exact commands for build, tests, calibration, and simulation.

## Status

| Item | Tested in simulation | Tested with software stand-in for the boards | Tested on the robot |
| --- | --- | --- | --- |
| Binary UART protocol v1 + CRC-16 + golden vectors | no | yes | no |
| `rover_hw_driver` base driver (ramp, clamp, timeout, arm/e-stop, clock sync) | no | yes | no |
| `gas_adapter_node` (power-law screening curves, baseline cal, warm-up gate) | no | yes | no |
| `ekf_node` + 3 s startup gyro-bias calibration + stationary detector | yes (`hw_profile:=true`) | yes | no |
| `odom_diagnostics` (covariance sanity + encoder/gyro disagreement) | yes (`hw_profile:=true`) | yes | no |
| `slam_toolbox` + Nav2 hardware configs (`config/hw/*`) | yes (`hw_profile:=true`) | no | no |
| Frontier explorer + 3-tier progress watchdog | yes (`hw_profile:=true`) | yes (offline unit tests) | no |
| Cliff detector + velocity guard (VL53L1X contract) | yes (`hw_profile:=true`) | yes (topic/QoS check) | no |
| Calibration and bench tools (`bench_check`, `jog`, `calibrate_*`) | no | partial (protocol/driver layer) | no |
| RPLIDAR `sllidar_ros2` launch include | no | no | no |
| Pi 5 `Dockerfile` (arm64) and `scripts/pi_setup.sh` | no | no | no |
| ESP32-S3 Board A and Board B firmware (`firmware-cad` branch) | no | yes (native tests + `pio run` compile) | no |

## Known failure points

| Symptom | Cause | Fix |
| --- | --- | --- |

## Not implemented

Robotic arm, mission behaviour tree, task execution, soil capture.
