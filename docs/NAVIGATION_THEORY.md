# Autonomous Navigation Theory in Plain Language

This document explains how the rover drives through an unknown mine tunnel without GPS, remote steering, or human intervention, and how it finds its way back to the entrance.

## 1. How the Rover Senses the Tunnel

Underground tunnels have no satellite signal and often have poor lighting, dust, and smoke. The rover uses four complementary sensor groups:

- **2D Spinning LiDAR (RPLIDAR A1)**: Sits on the top deck at `0.25 m` height and sweeps a horizontal laser beam 360 degrees, 8 times per second, measuring 1080 distance points per turn out to 12 metres. This gives a cross-section slice of the tunnel walls and large obstacles.
- **Wheel Encoders and 6-Axis IMU (BNO085)**: Optical encoders on the left and right drive sprockets count how far each track turns. A gyroscope and accelerometer inside the IMU measure how fast the body rotates and how steeply it pitches on ramps. Magnetometers (compasses) are turned off because steel supports, ore, and motor currents distort magnetic fields underground.
- **Time-of-Flight (ToF) Laser Rangefinders (4x VL53L1X)**: Because the 2D LiDAR only looks horizontally at `0.25 m` height, it cannot see holes in the floor. Two downward-tilted ToF sensors watch the floor ahead of the tracks for pits or drop-offs, while two forward ToF sensors watch low obstacles below the LiDAR plane.
- **Gas and Temperature Sensors (MQ-4, MQ-7, MQ-136, AO-03, MCP9808)**: Measure raw electrical signals that respond to methane (CH4), CO / reducing gases, H2S, oxygen level (O2), and air temperature. These produce hazard screening flags stamped onto the rover's map.

## 2. How It Knows Where It Is (Dead Reckoning and EKF)

Between laser scans, the rover tracks its short-term motion by combining wheel encoders and the IMU inside an **Extended Kalman Filter (EKF)** running 30 times per second:

1. **Forward speed comes from the tracks**: Averaging the left and right encoder speeds gives a reliable estimate of forward distance over short intervals.
2. **Turning rate comes from the gyroscope**: When a tracked vehicle turns, its rubber belts scrub sideways against the ground. Because of this skid slip, comparing left and right wheel counts exaggerates turns by roughly 8% to 23%. The EKF assigns a large uncertainty to wheel-derived turn rate and trusts the bias-corrected gyroscope instead.
3. **Startup bias removal and zero-velocity clamping**: All MEMS gyroscopes have a tiny constant offset at power-up. The driver keeps the motors locked for the first 3 seconds while stationary, measures that offset, and subtracts it from every future reading. Whenever the encoders, commands, and gyro agree that the rover is parked, a stationary detector feeds an exact zero-velocity measurement into the EKF so the pose does not creep while standing still.

The EKF publishes the smooth local transform `odom -> base_link`.

## 3. How It Builds a Map (2D Graph SLAM)

Even a good EKF slowly drifts over tens of metres. **SLAM (`slam_toolbox`)** removes that accumulated drift while building a top-down 2D grid map (`/map`) divided into `5 cm x 5 cm` squares:

- Each square is marked **unknown** (`-1`), **free floor** (`0`), or **occupied wall** (`100`).
- Every time the rover moves `0.30 m` or turns `0.30 rad`, SLAM aligns the newest 360-degree laser scan against recent scans (scan matching) and adds a node to a pose graph.
- If the rover loops back into a junction it visited earlier, SLAM recognises the matching wall geometry (loop closure) and adjusts the entire graph so corridors snap back into alignment.
- SLAM publishes the drift-correction transform `map -> odom`. Chaining `map -> odom -> base_link` gives the rover's position on the map.

## 4. How It Picks Where to Explore (Frontier Exploration)

To explore an unknown tunnel without preset waypoints, the `frontier_explorer` node inspects `/map` once per second:

1. **Find frontiers**: A frontier cell is a known-free floor cell touching at least one unknown cell (and not directly touching a wall). Adjacent frontier cells are grouped into clusters, which represent open doorways or unexplored tunnel continuations.
2. **Pick a safe stand-off point**: For each cluster larger than 8 cells, the explorer finds a nearby free cell with safe clearance from walls so the rover never tries to drive its body into an unmapped edge.
3. **Score candidates**: Each candidate is scored by `distance_weight * distance - size_weight * frontier_width`. Nearby openings are explored thoroughly before travelling far away, while wider passages get a modest bonus.
4. **Watchdog and blacklisting**: If a frontier goal fails twice, or if the hardware progress watchdog sees less than `0.30 m` of movement over `60 s`, that region is blacklisted so the rover moves on instead of getting stuck forever.

## 5. How It Avoids Obstacles and Floor Pits

Path planning and safety work in three layers:

1. **Global Planner (`SmacPlanner2D`)**: Computes a collision-free route across `/map` from the rover's current pose to the chosen frontier goal, staying clear of walls using an inflation buffer around the `0.57 m x 0.54 m` rectangular chassis footprint.
2. **Local Controller (`RotationShim + RegulatedPurePursuit`)**: Turns in place when facing away from the path, then follows the path smoothly at up to `0.30 m/s`, slowing down on tight turns and near walls.
3. **Independent Cliff Guard (`cliff_detector + velocity_guard`)**: Runs outside the planner. From the downward ToF mount height (`0.22 m`), tilt (`40 deg`), and IMU pitch angle (so ramp crests are not mistaken for cliffs), `cliff_detector` predicts the expected distance to flat ground. If a downward ToF reads much farther than expected or gets no return, it injects virtual lethal obstacle points into Nav2's costmaps AND signals `velocity_guard` to block all forward velocity commands immediately while still allowing reverse and turn-in-place recovery.

## 6. How It Comes Home

When the rover wakes up and receives its first valid SLAM pose, `frontier_explorer` records that `(x, y, yaw)` coordinate as **home**. Exploration ends when either:

- Four consecutive map checks find zero remaining reachable frontiers (the reachable tunnel network is mapped), or
- The mission time budget expires.

The explorer switches state from `exploring` to `returning` and sends the stored home coordinate to Nav2. Because the entire tunnel back to the entrance is now mapped in `/map`, `SmacPlanner2D` plans a direct route back through the known corridors until the rover parks within `0.35 m` of its starting point and reports `done`.
