# Hardware Calibration Guide and Assumed Parameters

No assumed hardware constant is hidden inside source code. Every unmeasured pin, geometry ratio, electrical divider, control gain, and sensor curve parameter lives in `config/hw/*.yaml` (on branch `hardware`) or `firmware/*/include/board_config.h` (on branch `firmware-cad`). Measure and update every entry below before autonomous floor tests.

## Values to Measure

### 1. Serial Ports and Device Symlinks (`config/hw/driver_hw.yaml`, `scripts/pi_setup.sh`)

| Parameter | Assumed Value | Where Defined | How to Measure / Verify |
| --- | --- | --- | --- |
| `motion_port` | `/dev/rover_motion` (`ttyAMA0`) | `config/hw/driver_hw.yaml`, `scripts/pi_setup.sh` | Check which Pi 5 header UART (or USB-UART `ATTRS{serial}`) connects to Board A; update `/etc/udev/rules.d/99-minesetu-rover.rules` and verify with `ls -l /dev/rover_motion`. |
| `sense_port` | `/dev/rover_sense` (`ttyAMA2`) | `config/hw/driver_hw.yaml`, `scripts/pi_setup.sh` | Check which Pi 5 header UART (or USB-UART serial) connects to Board B; verify `ls -l /dev/rover_sense`. |
| `baudrate` | `921600` (`8N1`) | `config/hw/driver_hw.yaml`, both `board_config.h` | Confirm clean `HEARTBEAT` exchange (`motion_crc_errors: 0`, `sense_crc_errors: 0`) over a 60 s run of `tools/bench_check.py`. |
| `lidar_port` / `lidar_baudrate` | `/dev/ttyUSB0` @ `115200` | `config/hw/driver_hw.yaml` | Plug in RPLIDAR USB adapter, inspect `dmesg | tail` and `sllidar_ros2` model spec (`115200` for A1M8, `256000` for A2M12/A3). |
| `laser_yaw_offset_rad` | `0.0 rad` | `config/hw/driver_hw.yaml` | Park the rover parallel to a straight wall (`0.0 rad` body yaw), view `/scan` in RViz alongside `base_link`, measure wall tilt angle in radians, and set `laser_yaw_offset_rad` so the scanned wall aligns parallel to `+x`. |

### 2. Tracked Drivetrain Kinematics and Odometry (`config/hw/driver_hw.yaml`)

| Parameter | Assumed Value | Where Defined | How to Measure / Verify |
| --- | --- | --- | --- |
| `counts_per_wheel_rev` | `1440.0` counts/rev | `config/hw/driver_hw.yaml` | Lift tracks off ground, mark one drive sprocket tooth, run `python3 tools/calibrate_encoders.py --turns 5`, rotate sprocket 5 exact turns (or count 5 turns on video during a slow `tools/jog.py` run if worm-gear locks the shaft), and copy the printed value. |
| `left_encoder_sign`, `right_encoder_sign` | `+1`, `+1` | `config/hw/driver_hw.yaml`, `board_a_motion/include/board_config.h` | Run `python3 tools/bench_check.py --check-encoder-sign --wheels-off-ground`; both `d_left` and `d_right` must be positive when tracks move forward. |
| `wheel_radius_m` | `0.063 m` | `config/hw/driver_hw.yaml` | Drive the rover straight forward on flat floor for ~`3.0 m` at `0.15 m/s`, measure true tape-measure distance `D_true` vs `/odom` distance `D_odom`, and scale `wheel_radius_m_new = wheel_radius_m_old * (D_true / D_odom)`. |
| `effective_track_separation_m` | `0.564 m` (`0.4907 m * 1.15`) | `config/hw/driver_hw.yaml` | Place rover on representative floor surface and run `python3 tools/calibrate_spin.py --angular-vel 0.35 --duration-s 6.0`. It compares bias-corrected BNO085 gyro angle against `(ds_right - ds_left)` and prints `effective_track_separation_m`. |
| `max_angular_vel_radps`, linear/angular ramps | `0.55 rad/s`, `0.45 / 0.90 m/s^2`, `1.0 / 1.8 rad/s^2` | `config/hw/driver_hw.yaml` | Verify worm-gear gearbox and MDDS5 current stay well below limit during start/stop and spot turns without track skipping. |
| `odom_vx_stddev_mps`, `odom_vyaw_stddev_radps`, `imu_gyro_stddev_radps`, `imu_accel_stddev_mps2` | `0.025 m/s`, `0.50 rad/s`, `0.004 rad/s`, `0.04 m/s^2` | `config/hw/driver_hw.yaml` | Record a 30 s stationary bag and a 30 s driving bag with `bash tools/record_bag.sh`; compute stationary IMU noise stddev and keep `odom_vyaw_stddev_radps >= 0.35` so gyro dominates yaw rate during skid turns. |
| `empty_voltage_v`, `full_voltage_v` | `10.5 V`, `12.6 V` | `config/hw/driver_hw.yaml` | Set to match actual battery chemistry cell count (for example, 3S Li-ion `10.5-12.6 V` vs 4S LiFePO4 `11.2-14.4 V`). |

### 3. Board A Firmware Pins and Motor Control (`firmware/board_a_motion/include/board_config.h`)

| Constant | Assumed Value | How to Measure / Verify |
| --- | --- | --- |
| `PIN_PI_UART_RX`, `PIN_PI_UART_TX` | `GPIO 18`, `GPIO 17` | Continuity-check Board A PCB traces to Pi 5 UART0 TX/RX (confirm TX->RX crossover). |
| `PIN_MOTOR_L_PWM`, `PIN_MOTOR_L_DIR`, `PIN_MOTOR_R_PWM`, `PIN_MOTOR_R_DIR` | `GPIO 4, 5, 6, 7` | Continuity-check to Cytron MDDS5 `AN1`, `IN1`, `AN2`, `IN2`. |
| `MOTOR_L_DIR_INVERT`, `MOTOR_R_DIR_INVERT` | `false`, `false` | Verify forward track direction during `tools/jog.py --wheels-off-ground --vx 0.05`. |
| `MOTOR_PWM_FREQ_HZ` | `20000 Hz` | Confirm MDDS5 accepts 20 kHz cleanly with an oscilloscope on `AN1`/`AN2`. |
| `PIN_ENC_L_A/B`, `PIN_ENC_R_A/B` | `GPIO 15, 16` and `GPIO 1, 2` | Verify 3.3 V logic high/low pulses on each pin while rotating sprockets. |
| `PIN_I2C_SDA`, `PIN_I2C_SCL`, `BNO085_I2C_ADDR` | `GPIO 8, 9`, `0x4A` | Verify `STATE_FLAG_IMU_OK` (`bit 3`) is set in `/hw/enc_raw` flags; check `AD0/SA0` jumper on BNO085 breakout (`0x4A` default, `0x4B` if pulled high). |
| `PIN_BATTERY_ADC`, `BATTERY_DIVIDER_RATIO`, `BATTERY_UNDERVOLT_MV` | `GPIO 10`, `5.70` (`47k/10k`), `9800 mV` | Measure true battery terminal voltage with a multimeter, compare against `/battery` `voltage`, and adjust `BATTERY_DIVIDER_RATIO = V_multimeter / V_adc_pin`. |
| `FULL_SCALE_TICKS_PER_S`, `DEFAULT_DEADBAND_PWM`, `DEFAULT_KP`, `DEFAULT_KI`, `DEFAULT_KF` | `2200 ticks/s`, `0.06`, `0.45`, `1.20`, `0.80` | With tracks off ground, ramp PWM duty up from `0.01` to find minimum duty that overcomes worm-gear static friction (`deadband_pwm`), measure unloaded max `vel_left_ticks_s` at `100%` duty (`FULL_SCALE_TICKS_PER_S`), then tune `kf`, `kp`, `ki` in `config/hw/driver_hw.yaml` (`mcu_pi_controller`, applied without reflashing via `MSG_CONFIG`). |

### 4. Board B Firmware Pins, ToF Geometry, and Gas Dividers (`firmware/board_b_sense/include/board_config.h`, `config/hw/gas_sensors.yaml`)

| Constant / Parameter | Assumed Value | Where Defined | How to Measure / Verify |
| --- | --- | --- | --- |
| `PIN_PI_UART_RX`, `PIN_PI_UART_TX` | `GPIO 18`, `GPIO 17` | `board_b_sense/include/board_config.h` | Continuity-check Board B traces to Pi 5 UART2 TX/RX. |
| `PIN_ADC_MQ4`, `PIN_ADC_MQ7`, `PIN_ADC_MQ136`, `PIN_ADC_AO03` | `GPIO 4, 5, 6, 7` | `board_b_sense/include/board_config.h` | Verify channel assignment against schematic and verify ADC pin voltage `<= 3.1 V` at 5 V sensor full-scale output. |
| `PIN_I2C_SDA`, `PIN_I2C_SCL`, `MCP9808_I2C_ADDR` | `GPIO 8, 9`, `0x18` | `board_b_sense/include/board_config.h` | Confirm `/gas/temp` matches ambient thermometer (`0x18` when `A2=A1=A0=GND`). |
| `TOF_XSHUT_PINS[4]` & `TOF_I2C_ADDRS[4]` | `GPIO 10, 11, 12, 13` -> `0x30..0x33` | `board_b_sense/include/board_config.h` | Cover one VL53L1X lens at a time and confirm the corresponding ROS topic (`/tof/cliff_left`, `/tof/cliff_right`, `/tof/fwd_left`, `/tof/fwd_right`) drops to `0.04 m`. |
| Downward ToF mount pose (`xyz`, `tilt_rad`) and `range_margin_m` | `[0.2981, +/-0.11, 0.22] m`, `0.6981 rad` (`40 deg`), `0.30 m` | `config/cad_rover.yaml`, `config/hw/cliff_guard_hw.yaml` | Measure physical lens height above ground and downward pitch angle with a digital inclinometer; check flat-floor `/tof/cliff_*` reading (`~0.27-0.35 m`) and verify `/cliff_detected` stays `false` on flat floor and ramps up to `20 deg`, and turns `true` at a `>= 0.25 m` drop-off. |
| `voltage_divider_ratio` (`mq4`, `mq7`, `mq136`) | `1.6667` (`10 kOhm` top / `15 kOhm` bottom) | `config/hw/gas_sensors.yaml` | Measure sensor output pin `V_sensor` and ESP32-S3 ADC pin `V_adc` with a multimeter; set `voltage_divider_ratio = V_sensor / V_adc`. |
| `load_resistance_kohm` (`mq4`, `mq7`, `mq136`) | `20.0`, `10.0`, `20.0 kOhm` | `config/hw/gas_sensors.yaml` | Measure load resistor `R_L` (or trimpot setting) on each MQ breakout board with power off. |
| `r0_clean_air_kohm` (`mq4`, `mq7`, `mq136`) & `ma_clean_air_20_9pct` (`ao03`) | `11.0`, `3.5`, `15.0 kOhm`, `0.1003 mA` | `config/hw/gas_sensors.yaml` | Warm up sensors in clean outdoor air (`>= 120 s`; 24 h burn-in for new sensors) and run `ROS_DOMAIN_ID=8 python3 tools/calibrate_gas_baseline.py --samples 60`. Copy the printed `r0_clean_air_kohm` and `ma_clean_air_20_9pct` values into `config/hw/gas_sensors.yaml`. |
| `power_law_a`, `power_law_b` (`mq4`, `mq7`, `mq136`) & `tia_gain_v_per_ma` (`ao03`) | Datasheet graph fits (`1012.7 / -2.786`, `99.04 / -1.518`, `36.73 / -3.012`, `12.0 V/mA`) | `config/hw/gas_sensors.yaml` | Measure AO-03 feedback resistor (`V/mA = R_feedback_kOhm`); if bump-test gas cylinders are available in a fume hood, check screening flag trigger points (remember outputs remain qualitative screening flags only). |
