# Running the Simulation

All commands below assume Ubuntu 22.04 with ROS 2 Humble and Gazebo Fortress (`ign gazebo`). Use `ROS_DOMAIN_ID=42` for simulation runs.

## Build

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run Unit Tests and Contract Check

```bash
python3 -m pytest -p no:anyio src tests tools/test_score_map.py
python3 tools/check_contract.py --offline
```

## Run Navigation Benchmarks (Headless)

Run the Nav2 benchmark in `corridor_long` or `mine_combined_video` with gas enabled:

```bash
ROS_DOMAIN_ID=42 python3 tools/nav_test.py --world-id corridor_long --world-seed 1 --gas
ROS_DOMAIN_ID=42 python3 tools/nav_test.py --world-id mine_combined_video --world-seed 1 --gas
```

Other worlds (`loop`, `zigzag`, `mine_combined`, `ramp_5`, `ramp_10`, `ramp_15`, `ramp_20`) can be passed to `--world-id`. Note that `loop` and `zigzag` are hazard test worlds with pits where some goals are intentionally unreachable.

## Run Autonomous Frontier Exploration (Headless)

Plain exploration with gas enabled:

```bash
ROS_DOMAIN_ID=42 python3 tools/explore_test.py --world-id mine_combined_video --world-seed 1 --gas
```

Full visual mode (dark mine lighting, headlamp, chase camera, and gas):

```bash
ROS_DOMAIN_ID=42 python3 tools/explore_test.py --world-id mine_combined_video --world-seed 1 --gas --look --video-cam
```

## View in the 3D GUI

Launch Gazebo Fortress (and RViz when `--nav` or `--explore` is passed) using `tools/view3d.sh`:

```bash
# Plain 3D world view
ROS_DOMAIN_ID=42 bash tools/view3d.sh corridor_long

# Nav2 + RViz + gas
ROS_DOMAIN_ID=42 bash tools/view3d.sh mine_combined_video --nav --gas

# Autonomous exploration + gas + chase-cam GUI layout + dark mine look
ROS_DOMAIN_ID=42 bash tools/view3d.sh mine_combined_video --explore --gas --video --look
```

To open the terminal gas HUD in another terminal during a live run:

```bash
ROS_DOMAIN_ID=42 python3 tools/gas_hud.py
```

## Score Gas Logs

After a run with `--gas`, score the recorded CSV log:

```bash
python3 tools/score_gas.py --csv runs/<run_dir>/gas_sim.csv --profile NIOSH_OSHA --out-dir runs/<run_dir>/gas_scores
```
