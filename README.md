# Autonomous Mine-Exploration Rover (Simulation)

This repository holds the ROS 2 Humble and Gazebo Fortress simulation workspace for an autonomous underground mine-exploration rover.

## The Problem

After a blast in an underground mine, the air can hold toxic or explosive gases, the roof and walls may be unstable, and visibility is low. Sending a human crew in first puts lives at risk. A small tracked rover can enter the tunnel ahead of people, build a 2D map of the passage, flag pockets of hazardous gas, and return to the entrance.

## What the Rover Does in Simulation

In Gazebo Fortress, a tracked rover drives through procedural mine tunnels using only onboard sensors: a 2D LiDAR, wheel odometry, an IMU, forward and downward time-of-flight (ToF) rangefinders, a camera, and simulated gas and temperature sensors. It fuses wheel odometry and IMU gyro data with an Extended Kalman Filter (EKF), builds a live 2D occupancy map with SLAM, avoids walls and floor pits with a cliff-guard layer, explores unknown corridors autonomously using frontier exploration, and returns to its starting point.

Ground-truth pose and ground-truth maps from the simulator are used only by offline scoring scripts. The navigation, mapping, and gas-alarm nodes never read ground truth.

![Mine exploration look mode](docs/images/p12_look_start.png)

## Quick Start

Build the workspace (ROS 2 Humble on Ubuntu 22.04):

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Run an autonomous exploration benchmark in the combined mine world:

```bash
ROS_DOMAIN_ID=42 python3 tools/explore_test.py --world-id mine_combined_video --world-seed 1 --gas
```

Open the 3D Gazebo and RViz view with dark mine lighting, rover headlamp, chase camera, and gas simulation:

```bash
ROS_DOMAIN_ID=42 bash tools/view3d.sh mine_combined_video --explore --gas --video --look
```

See [docs/RUNNING.md](docs/RUNNING.md) for all world names, test commands, and options.

## Results Summary

Fresh single-run results from this release are recorded in [docs/RESULTS.md](docs/RESULTS.md). Across the plain runs on `corridor_long_s1` and `mine_combined_video_s1`, the rover reached all preset navigation goals (`8/8` and `12/12`) and completed autonomous exploration (`93.2%` coverage, `0.487 m` return-home error) with zero falls and zero wall touches. In the single full visual exploration run (`look` plus chase camera), it did not complete before the 1200 s sim-time timeout (`94.4%` coverage, `842` wall touches, `48.652 m` from home, `RTF=0.641`); exploration in look mode at low real-time factor is a known limitation.

## Scope and Limitations

This repository covers the software and physics simulation stack only. No CAD meshes are included; the simulated rover uses primitive box and cylinder shapes that match the chassis dimensions and ground clearance.

- Sensor parameters, gas response curves, and alarm thresholds are assumed values to be calibrated on hardware, not certified measurements.
- Gas outputs are screening flags only, not calibrated concentrations or regulatory certification.
- The 2D LiDAR sits at 0.25 m height, so steep upward ramps appear as walls in the 2D map.
- The chassis is modelled as a rigid body without torsion-spring suspension.

Hardware, firmware, CAD/schematics, and camera integration work live on separate branches (`hardware`, `firmware-cad`, and `camera`), which are currently in progress.

## Repository Map

- `src/rover_description/` — Rover URDF/xacro model and sensor frame tests.
- `src/sim_gz/` — Gazebo Fortress launch files, world SDF generator, bridges, and sensor adapters.
- `src/rover_worlds/` — Procedural tunnel world generator, ground-truth maps, and geometry tests.
- `src/rover_nav/` — Scan masking, cliff detector, velocity guard, frontier explorer, and Nav2 launch.
- `src/rover_gas/` — Analytic gas field, sensor models, screening-flag evaluator, and gas sim node.
- `src/rover_bringup/` — Top-level launch files (`sim`, `mapping`, `full_nav`) and TF helpers.
- `src/rover_interfaces/` — Custom ROS 2 message definitions (`Event`, `GasReading`).
- `config/` — YAML configuration for rover, sensors, Nav2, EKF, SLAM, cliff guard, gas, and worlds.
- `worlds/` — Pre-generated SDF worlds, ground-truth maps, and hazard maps.
- `tools/` — Benchmark runners, scoring scripts, contract checker, look-world generator, and GUI launchers.
- `tests/` — Integration tests for look-world generation and the gas HUD.
- `docs/` — Plain-language guides, architecture, design notes, gas documentation, and results.

## Team

- **Team**: Team RAW, SFIT Mumbai
- **Competition**: Vishwakarma 2026-27 (IIT Hyderabad)
- **Members**: Marmik Parmar, Saish Loke, Tanish Gaddam, Krish Dankhara, Shail Raut
- **Mentor**: Mr. Ramjee Yadav

## Links and Metadata

- Video (simulation): `<LINK TO BE ADDED>`
- Licence: to be decided

## Tools Used

`<TO BE FILLED BY THE TEAM>`
