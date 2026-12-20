# Hardware Safety Architecture and Operating Rules

This rover drives heavy worm-gear tracks and carries uncertified gas sensors. Read and verify every mechanism below before powering the drivetrain.

## 1. Hardware and Software Safety Layers

Safety does not rely on any single software node:

1. **Physical Motor Power Kill Switch (Primary Safety)**: A manual high-current disconnect wired in series with the battery supply feeding the Cytron MDDS5 motor driver. Cutting this switch removes energy from the motors regardless of firmware or Linux state while optionally leaving Pi 5 / telemetry powered for diagnostics.
2. **Default-Disarmed Boot**: Both Board A firmware and `base_driver` boot in the **disarmed** state (`PWM = 0`). Incoming `/cmd_vel_nav` messages are ignored and zeroed until two conditions are met:
   - The 3-second stationary startup gyro-bias calibration finishes (`/imu/bias_ready == true`), and
   - An operator explicitly calls `/arm` (`std_srvs/srv/SetBool`, `data: true`) while Board A's UART heartbeat is alive and fault-free.
3. **250 ms Board A Firmware Watchdog**: Board A tracks the arrival timestamp of valid `CMD` and `HEARTBEAT` frames from the Pi. If neither arrives for `250 ms` (for example, Pi crash, container stop, or unplugged UART wire), Board A zeroes left and right PWM outputs in hardware within 10 ms and emits `FAULT_CODE_WATCHDOG`.
4. **500 ms `base_driver` Command and Heartbeat Timeouts**:
   - If Nav2 or `velocity_guard` stops publishing `/cmd_vel_nav` for `0.50 s`, `base_driver` ramps wheel velocity targets down to zero.
   - If Board A stops sending valid frames for `0.50 s`, or reports an error-severity `FAULT` (such as battery undervoltage `< 9.8 V`), `base_driver` immediately transitions to **disarmed**.
5. **Latched Software `/estop` Service**: Calling `ros2 service call /estop std_srvs/srv/Trigger "{}"` sends `ACTION_ESTOP` (`0xFF`) and zero velocity to Board A, latching both Board A and `base_driver` off. Even continuous `/cmd_vel_nav` traffic cannot move the tracks until an explicit `/arm` (`data: true`) clears the latch.
6. **Independent Downward-ToF Cliff Guard (`cliff_detector` + `velocity_guard`)**: Runs outside Nav2's Behaviour Tree. Whenever either downward VL53L1X sensor detects range exceeding the pitch-compensated floor threshold (or loses floor return), `velocity_guard` blocks positive forward `linear.x` within the computed braking distance `d_stop = v * t_lat + v^2 / (2 * a_brake) + margin`, while permitting reverse and rotation away from the edge. If downward ToF messages go stale (`> 0.50 s`), the stale sensor is dropped and diagnostics flag the fault.
7. **No Gamepad or Unbounded Teleoperation**: There is no joystick, gamepad, or continuous keyboard teleoperation node in this repository. Bench testing uses only `tools/jog.py`, which requires `--wheels-off-ground`, clamps linear speed to `<= 0.08 m/s`, enforces a `<= 5.0 s` duration with 20 Hz deadman keepalives, and disarms on exit.

## 2. Gas Screening Disclaimer

- All outputs from `gas_adapter` (`/gas/flags`, `/gas/readings/*`, `/gas/map/*`) are **uncalibrated screening flags only**.
- Metal-oxide sensors (MQ-4, MQ-7, MQ-136) exhibit strong cross-sensitivity to H2, alcohol vapours, humidity, and temperature, and require clean-air baseline calibration before each deployment.
- On Board B, **MQ-7 runs at constant 5.0 V** rather than the datasheet's cycled `60 s @ 5.0 V / 90 s @ 1.4 V` purge-and-sense schedule. Consequently, MQ-7 acts strictly as a qualitative CO / reducing-gas indicator.
- **Never use rover gas readings to certify an underground space safe for human entry.** Certified personal multi-gas detectors and statutory mine ventilation procedures remain mandatory for human crews.

## 3. Electrical Protection Checklist

- **3.3 V GPIO ceiling on ESP32-S3**: Verify resistor dividers (`10 kOhm` top / `15 kOhm` bottom or equivalent) on all 5 V analog outputs before inserting ESP32-S3 modules.
- **MDDS5 mode switches**: Verify Sign-Magnitude (`PWM + DIR`) mode before motor power-up so `0%` PWM means zero motor voltage.
- **Worm-gear stall current**: Worm-gear gearboxes cannot be back-driven and draw high stall current if mechanically jammed. Fuse the MDDS5 battery input appropriately for the motor and track stall rating.
