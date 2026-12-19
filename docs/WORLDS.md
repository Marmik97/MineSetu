# Test Worlds

All worlds live in `worlds/` and are generated deterministically from `config/worlds.yaml` using `rover_worlds`. Each world includes an SDF file, a ground-truth occupancy map (`_gt_map.pgm`), and a hazard map (`_hazards.pgm`).

## Main Benchmark Worlds

- `corridor_long_s1`: A 40 m straight tunnel with flat floor, no pits, no rubble, and no gas sources. Used as a clean baseline for SLAM drift, odometry, and Nav2 goal tracking.
- `mine_combined_video_s1`: A combined mine course chaining a straight corridor, a zigzag section, and a loop, with no pits (`num_pits: 0`), smooth walls, and 12 line-of-sight goals. Used for full autonomous exploration and gas-mapping demos.
- `mine_combined_s1`: The full combined mine course with wall roughness, pits, and a ramp pair.

## Hazard Test Worlds

The following worlds are **hazard test worlds**. They exist to test the cliff guard and obstacle handling, and they contain features where some goals are **intentionally unreachable** (for example, goals placed across a 0.50 m pit or behind a full rockfall):

- `loop_s3`: A looped tunnel with branch passages, rubble, and two 0.50 m floor pits. Used to verify that the cliff guard stops before pits and blacklists unreachable goals.
- `zigzag_s2`: A 5-segment zigzagging tunnel with 25-50 deg bends, rubble, and two floor pits.

## Ramp and Climb Worlds

- `ramp_5_s1`, `ramp_10_s1`, `ramp_15_s1`, `ramp_20_s1`: Straight tunnels with 5, 10, 15, and 20 degree ramps and flat landings, used to test climbing and pitch-compensated cliff detection.
- `climb_s1`: A test-only step-ridge course (5, 10, 15, 20 cm ridges) for checking track climb limits and forward ToF coverage.
