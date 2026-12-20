# Hardware and Firmware Command Reference

All commands assume the `hardware` branch is checked out at the workspace root (`rover_hw`) and the `firmware-cad` branch is checked out at the firmware worktree (`rover_fw`).

## 1. Build Hardware Workspace (ROS 2 Humble)

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

On the Raspberry Pi 5 (skip Gazebo simulation packages):

```bash
source /opt/ros/humble/setup.bash
touch src/sim_gz/COLCON_IGNORE src/rover_worlds/COLCON_IGNORE
colcon build --symlink-install
source install/setup.bash
```

## 2. Protocol Golden Test Vectors and Unit Tests (`ROS_DOMAIN_ID=80`)

Regenerate golden test vectors JSON from the Python reference implementation:

```bash
python3 tools/gen_protocol_vectors.py --out config/hw/protocol_golden_vectors.json
```

Run the full Python unit and software-in-the-loop PTY test suite:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=80 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -v \
  src/rover_hw_driver/test \
  src/rover_nav/test \
  src/rover_gas/test \
  src/rover_description/test \
  src/rover_worlds/test \
  tests \
  tools/test_score_map.py
```

Validate the ROS topic/frame contract offline:

```bash
python3 tools/check_contract.py --offline
```

## 3. Laptop Software Stand-In Demo (`fake_mcu`, No Hardware Required)

Run both emulated ESP32-S3 boards over POSIX PTYs together with `hw.launch.py` (`base_driver`, `gas_adapter`, `robot_state_publisher`, `ekf_node`, `odom_diagnostics`):

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=80 ros2 run rover_hw_driver fake_mcu --demo --duration-s 10.0
```

## 4. Hardware-Profile Simulation and 3D View (`ROS_DOMAIN_ID=81`)

Headless hardware-profile exploration benchmark (`corridor_long_s1` and `mine_combined_video_s1`):

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=81 python3 tools/explore_test.py --world-id corridor_long --world-seed 1 --hw-profile
ROS_DOMAIN_ID=81 python3 tools/explore_test.py --world-id mine_combined_video --world-seed 1 --hw-profile
```

Interactive 3D Gazebo + RViz view with hardware profile (plain look, no CAD visual):

```bash
ROS_DOMAIN_ID=81 bash tools/view3d.sh mine_combined_video --explore --hw-profile
```

## 5. Raspberry Pi 5 Setup, Docker, and Bringup (`ROS_DOMAIN_ID=8`)

One-time Pi 5 host setup (UART overlays, disable serial console, udev symlinks, `dialout` group, `ROS_DOMAIN_ID=8`, disabled systemd unit):

```bash
sudo bash scripts/pi_setup.sh
sudo reboot
```

Native Pi 5 bringup (motors stay disarmed until `/arm` is called):

```bash
bash scripts/pi_run.sh                                # driver + EKF + LiDAR + gas
bash scripts/pi_run.sh nav:=true                      # + SLAM + Nav2 + cliff guard
bash scripts/pi_run.sh nav:=true explore:=true        # + autonomous frontier explorer
```

Docker Compose bringup on Pi 5 (ARM64 image):

```bash
docker compose build
docker compose up
```

## 6. Bench Verification, Arming, E-Stop, Calibration, and Bag Recording

Run with tracks suspended off the ground first:

```bash
ROS_DOMAIN_ID=8 python3 tools/bench_check.py
ROS_DOMAIN_ID=8 python3 tools/bench_check.py --check-encoder-sign --wheels-off-ground
ROS_DOMAIN_ID=8 python3 tools/jog.py --wheels-off-ground --vx 0.05 --duration-s 1.5
```

Arm, disarm, and software emergency stop:

```bash
ROS_DOMAIN_ID=8 ros2 service call /arm std_srvs/srv/SetBool "{data: true}"
ROS_DOMAIN_ID=8 ros2 service call /arm std_srvs/srv/SetBool "{data: false}"
ROS_DOMAIN_ID=8 ros2 service call /estop std_srvs/srv/Trigger "{}"
```

Calibration tools and telemetry bag recording:

```bash
ROS_DOMAIN_ID=8 python3 tools/calibrate_encoders.py --turns 5
ROS_DOMAIN_ID=8 python3 tools/calibrate_spin.py --angular-vel 0.35 --duration-s 6.0
ROS_DOMAIN_ID=8 python3 tools/calibrate_gas_baseline.py --samples 60
ROS_DOMAIN_ID=8 bash tools/record_bag.sh
```

## 7. ESP32-S3 Firmware Build and Native Tests (`firmware-cad` Branch)

Run native C++17 protocol/controller unit tests and compile both ESP32-S3 firmwares:

```bash
bash firmware/build_all.sh
```

Native unit tests only:

```bash
bash firmware/build_all.sh --test-only
```

Flash Board A (motion) or Board B (sense) over USB:

```bash
cd firmware/board_a_motion && pio run -e esp32s3 -t upload --upload-port /dev/ttyACM0
cd firmware/board_b_sense  && pio run -e esp32s3 -t upload --upload-port /dev/ttyACM0
```
