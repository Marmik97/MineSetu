# Design Decisions

This document explains the main engineering choices behind the simulation stack and why each trade-off was made.

## Tracked Drive and Simulation Fidelity

Gazebo Fortress includes a `TrackedVehicle` plugin, but in our installed version (`6.18.0`) it produced zero motion because the physics engine plugins lacked the required contact-properties callback. To get reliable tracked kinematics without blocking the rest of the stack, the rover uses six uniform-radius driven cylinders per side (`r = 0.050 m`) arranged along the track profile under `DiffDrive`, paired with chamfered chassis collision boxes (`0.0925 m` ground clearance).

This model climbs small ridges and scrubs realistically during turns, while running fast enough for automated testing. A known limitation is that the chassis is rigid: the eight torsion springs on the real design are omitted in physics.

## 2D LiDAR Height and the Ramp-Looks-Like-Wall Issue

The 2D LiDAR sits at `z = 0.25 m` above the ground contact plane, just above the rover deck (`0.2242 m`) so it clears the chassis and deck-mounted gas sensors.

Because a 2D LiDAR scans only a horizontal plane, any upward ramp steeper than a few degrees rises through `z = 0.25 m` a short distance ahead of the rover. For example, a 10-degree ramp reaches `0.25 m` at `1.42 m` from its base. `slam_toolbox` sees those hits as a solid wall across the corridor and cannot tell a ramp apart from a dead end. Solving this requires either a 3D LiDAR or tilt-compensated terrain classification, which is outside the current 2D stack.

## Obstacle Height Policy

To prevent the rover from high-centring on mid-height rocks that pass under the 2D LiDAR, world generation enforces a forbidden height band (`0.06 m < top < 0.23 m`). Every floor object in rover-reachable space is either low enough to drive over (`<= 0.06 m`) or tall enough (`>= 0.23 m`) to intersect the `0.25 m` LiDAR plane so Nav2 plans around it.

## Cliff Guard with Downward ToF

A horizontal LiDAR cannot see a pit in the floor. Two downward-angled ToF sensors (`40 deg` tilt, `27 deg` cone) watch the floor ahead of the tracks. Their cone hits flat ground around `0.46 m` in front of `base_link`, and the full cone fits inside a `0.50 m` pit.

When a reading exceeds the expected floor distance (compensated for rover pitch from the IMU), `cliff_detector` publishes `/cliff_points` into a dedicated non-clearing costmap layer so LiDAR rays passing over the pit cannot erase the hazard. An independent `velocity_guard` node also sits between Nav2 (`/cmd_vel_in`) and the base (`/cmd_vel`) to clamp or stop forward motion using a stopping-distance check, even if the planner has not yet replanned.

## Frontier Exploration Choice

We tested `m-explore-ros2` first, but on a 40 m straight corridor it stopped early at 13.5 m and did not return home. We wrote a custom `frontier_explorer` node instead.

Frontiers are known-free `/map` cells adjacent to unknown cells and clear of occupied cells, grouped by 8-connected clustering. Goal placement uses Euclidean distance transforms (EDT) so goals stay away from walls, scores targets by distance minus cluster size, blacklists regions after two failures, and records the starting pose in the `map` frame at `t = 0` so the rover returns home when exploration finishes.

## Gas Models, Maps, and Screening-Flag Wording

The gas simulator (`gas_sim_node`) samples an analytic post-blast tunnel field at the 3D positions of `gas_cluster_link` and `temp_link`, then applies sensor lag, cross-sensitivity, noise, and dropouts. Because it uses `/ground_truth/pose` only to query the field at the sensor links, and places `/gas/map/*` cells using the SLAM/EKF `map -> base_link` transform, the mapping and alarm pipeline transfers directly to hardware.

All gas outputs are described as **screening flags**, never calibrated concentrations (`mg/m3`) or regulatory certification. All sensor constants and thresholds in `config/gas.yaml` are assumed values to be calibrated against datasheets and real hardware.
