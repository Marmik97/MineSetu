# Step-by-Step Hardware Bringup Guide

Nothing in this repository has been run on the physical rover yet. Follow every step below in order before letting the tracks touch the floor. Keep a physical power cutoff within arm's reach at all times.

## 1. Before Applying Power

1. **Place the rover on a rigid bench stand** so both tracks hang completely clear of the table and cannot catch wires or clothing if they spin at full speed.
2. **Verify the physical emergency stop**: Confirm a physical series kill switch (or high-current XT60/breaker cutoff) is wired directly on the motor battery feed to the Cytron MDDS5 driver, independent of the Pi 5 and ESP32-S3 logic supply. Test that opening it removes power from the MDDS5 motor input rail.
3. **Check 5 V vs 3.3 V signal levels**:
   - ESP32-S3 GPIO pins are **3.3 V maximum** and are NOT 5 V tolerant.
   - Verify with a multimeter (before plugging in the ESP32-S3 boards) that every MQ gas sensor output passes through its resistor divider (`<= 3.0 V` at the ADC pin) and that quadrature encoder A/B outputs do not exceed `3.3 V`.
   - Confirm common ground (`GND`) connects Pi 5, Board A, Board B, sensor rails, and MDDS5 logic ground.
4. **Verify MDDS5 DIP switch mode**: Set the Cytron MDDS5 DIP switches to **PWM + DIR (Sign-Magnitude, Microcontroller Independent)** mode (`AN1/AN2` = PWM speed, `IN1/IN2` = direction). Do not use RC or Locked-Antiphase mode; Locked-Antiphase spins motors at full reverse when PWM is `0`!

## 2. Prepare the Raspberry Pi 5

Run the host setup script once on the Pi 5 and reboot so the hardware UARTs and `/dev/rover_*` symlinks become active:

```bash
sudo bash scripts/pi_setup.sh
sudo reboot
```

After rebooting, verify that your user is in `dialout`, `ROS_DOMAIN_ID` is `8`, and the serial devices exist:

```bash
id | grep dialout
echo "${ROS_DOMAIN_ID}"
ls -l /dev/rover_motion /dev/rover_sense /dev/ttyUSB0
```

If Board A and Board B are connected via USB-UART cables rather than Pi 5 GPIO header UART0/UART2, inspect `udevadm info -a -n /dev/ttyACM0` (or `/dev/ttyUSB*`), update `/etc/udev/rules.d/99-minesetu-rover.rules` with each board's `ATTRS{serial}`, and run `sudo udevadm control --reload-rules && sudo udevadm trigger`.

## 3. Build the Hardware Workspace on the Pi 5

Mark Gazebo packages ignored (if not using Docker) and build:

```bash
source /opt/ros/humble/setup.bash
touch src/sim_gz/COLCON_IGNORE src/rover_worlds/COLCON_IGNORE
colcon build --symlink-install
source install/setup.bash
```

*(Note: `Dockerfile` and `docker-compose.yml` are also provided for containerised deployment, but the ARM64 Docker build has not been tested on this x86_64 development laptop.)*

## 4. First Power-Up (Motors Disarmed, Tracks Off the Ground)

1. Leave the **motor power switch OFF** (logic 5 V / USB power ON for Pi 5, Board A, Board B, and RPLIDAR).
2. Keep the rover completely still on the stand and start the base hardware stack without Nav2:
   ```bash
   ROS_DOMAIN_ID=8 ros2 launch rover_hw_bringup hw.launch.py nav:=false explore:=false
   ```
3. Watch the terminal output for:
   - `Opened motion transport: /dev/rover_motion@921600`
   - `Opened sense transport: /dev/rover_sense@921600`
   - After 3 seconds of stillness: `Startup gyro-bias estimation complete: bias=(...) rad/s`
4. In a second terminal on the Pi (`ROS_DOMAIN_ID=8`), run the automated bench check:
   ```bash
   source /opt/ros/humble/setup.bash && source install/setup.bash
   ROS_DOMAIN_ID=8 python3 tools/bench_check.py
   ```
   Confirm `BENCH_CHECK PASS`: `/odom` and `/imu/data` near 50 Hz, all four `/tof/*` topics near 20 Hz, `/gas/temp` reading room temperature, and `motion_link_alive` / `sense_link_alive` both `true`.
5. Wave a flat card in front of each of the four VL53L1X sensors one at a time while running `ros2 topic echo /tof/cliff_left` (and `cliff_right`, `fwd_left`, `fwd_right`) to confirm none of the four XSHUT wires are swapped.

## 5. First Motor Spin and Encoder Polarity Check (Still Off the Ground)

1. Keep the tracks **off the ground** and turn **motor power ON** while keeping your hand on the physical kill switch.
2. Confirm the tracks remain completely stationary (`base_driver` always boots **disarmed**).
3. Run the automated encoder-sign pulse check (`0.05 m/s` for `0.6 s`):
   ```bash
   ROS_DOMAIN_ID=8 python3 tools/bench_check.py --check-encoder-sign --wheels-off-ground
   ```
   - Watch both tracks: both must creep **forward** briefly and stop.
   - If a track spins backward, flip `MOTOR_L_DIR_INVERT` or `MOTOR_R_DIR_INVERT` in `firmware/board_a_motion/include/board_config.h` (or swap motor leads M+ / M-).
   - If a track moves forward physically but `d_left` or `d_right` is negative, set `left_encoder_sign: -1` or `right_encoder_sign: -1` in `config/hw/driver_hw.yaml`.
4. Test software emergency stop latching while jogging for 3 seconds:
   - Terminal 2: `ROS_DOMAIN_ID=8 python3 tools/jog.py --wheels-off-ground --vx 0.05 --duration-s 4.0`
   - Terminal 3: `ROS_DOMAIN_ID=8 ros2 service call /estop std_srvs/srv/Trigger "{}"`
   - Verify both tracks stop immediately and refuse further motion until `/arm` (`data: true`) is explicitly called.

## 6. Calibration Before Floor Driving

Complete all measurements in [docs/CALIBRATION.md](CALIBRATION.md) (`counts_per_wheel_rev`, `wheel_radius_m`, `effective_track_separation_m`, `laser_yaw_offset_rad`, downward ToF cliff threshold check, and clean-air gas `R0` baselines) before enabling `nav:=true` or `explore:=true` on the floor.

## 7. First Supervised Floor Test

1. Place the rover in a clear, flat corridor with no nearby stairs or open pits.
2. Launch SLAM + Nav2 without autonomous exploration first:
   ```bash
   ROS_DOMAIN_ID=8 ros2 launch rover_hw_bringup hw.launch.py nav:=true explore:=false
   ```
3. Wait for the 3-second gyro-bias message, inspect `/map` and `/cliff_detected` (`false` on flat floor), then arm motors:
   ```bash
   ROS_DOMAIN_ID=8 ros2 service call /arm std_srvs/srv/SetBool "{data: true}"
   ```
4. Send a single `1.0 m` straight Nav2 goal in RViz (or via `ros2 action send_goal /navigate_to_pose ...`) while walking alongside with the physical kill switch ready.
5. Only after single-goal navigation, cliff-stop verification (testing at a mock step/foam edge), and return accuracy pass should you test `nav:=true explore:=true`.
