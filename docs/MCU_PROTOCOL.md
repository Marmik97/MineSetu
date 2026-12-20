# Microcontroller UART Protocol Specification (Version 1)

This document defines the binary framing and packet layouts used over the two 921600-baud 8N1 UART links between the Raspberry Pi 5 and the two ESP32-S3 microcontrollers (Board A: Motion, Board B: Sensing). Either side can be implemented from this specification alone.

## 1. Physical Layer and Link Assignment

- **UART settings**: `921600` baud, 8 data bits, no parity, 1 stop bit (`8N1`), no hardware or software flow control (`3.3 V` CMOS logic levels).
- **Board A (Motion)**: `/dev/rover_motion` on the Pi (`node_id = 0x01`). Carries `HEARTBEAT`, `CMD`, `CONFIG`, `ARM_ESTOP` (Pi to MCU) and `HEARTBEAT`, `STATE`, `FAULT` (MCU to Pi).
- **Board B (Sensing)**: `/dev/rover_sense` on the Pi (`node_id = 0x02`). Carries `HEARTBEAT` (Pi to MCU) and `HEARTBEAT`, `SENSORS`, `FAULT` (MCU to Pi).
- **Pi Host**: `node_id = 0x00`.

## 2. Wire Frame Format

All multi-byte integers (`uint16`, `int16`, `uint32`, `int32`) and floating-point numbers (`float32`, IEEE-754 binary32) are encoded in **little-endian** byte order.

```text
Offset  Size     Field      Description
------  -------  ---------  ---------------------------------------------------------------
0       1        sync0      0xAA
1       1        sync1      0x55
2       1        len        Payload length in bytes (0..64). Frames with len > 64 are invalid.
3       1        type       Message type identifier (see Section 4).
4       1        seq        Rolling 0..255 sequence number incremented per transmitted frame.
5       len      payload    Message payload bytes.
5+len   2        crc16      CRC-16/CCITT-FALSE (little-endian: low byte at 5+len, high at 6+len).
```

Total frame size on the wire is `7 + len` bytes.

## 3. Checksum Algorithm (CRC-16/CCITT-FALSE)

The 16-bit CRC is computed over `[len, type, seq, payload[0 .. len-1]]` (`3 + len` bytes, excluding the `0xAA 0x55` sync bytes):

- **Polynomial**: `0x1021`
- **Initial value**: `0xFFFF`
- **Input reflection**: `false`
- **Output reflection**: `false`
- **Final XOR**: `0x0000`
- **Standard check value**: ASCII `"123456789"` (`31 32 33 34 35 36 37 38 39`) produces `0x29B1` (stored on wire as `B1 29`).

Reference implementation in C:

```c
uint16_t crc16_ccitt_false(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; ++b) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}
```

### Receiver Resynchronisation Rules

1. Scan incoming bytes until `buf[0] == 0xAA` and `buf[1] == 0x55`. Discard any non-matching leading byte.
2. Wait until at least 5 header bytes are buffered. Read `len = buf[2]` and `type = buf[3]`.
3. If `len > 64`, or if `type` is a known message ID whose fixed payload size does not equal `len`, increment `length_errors`, discard `buf[0]` (only 1 byte, so an embedded `0xAA 0x55` inside the buffer is not skipped), and return to step 1.
4. Wait until `7 + len` bytes are buffered. Compare received `crc16` against `crc16_ccitt_false(&buf[2], 3 + len)`.
5. On CRC mismatch, increment `crc_errors`, discard `buf[0]`, and return to step 1.
6. On CRC match, deliver `(type, seq, payload)` and consume `7 + len` bytes.

## 4. Message Types and Payload Layouts

| Type ID | Name | Direction | Rate | Payload Length |
| --- | --- | --- | --- | ---: |
| `0x01` | `HEARTBEAT` | Both | 10 Hz (+ echo) | 10 B |
| `0x10` | `CMD` | Pi -> Board A | 50 Hz | 8 B |
| `0x11` | `STATE` | Board A -> Pi | 50 Hz | 48 B |
| `0x20` | `SENSORS` | Board B -> Pi | 20 Hz | 36 B |
| `0x30` | `CONFIG` | Pi -> Board A | On connect / arm | 24 B |
| `0x40` | `ARM_ESTOP` | Pi -> Board A | On service call | 2 B |
| `0x50` | `FAULT` | MCU -> Pi | On edge + 2 Hz | 10 B |

### 4.1 `HEARTBEAT` (`type = 0x01`, `len = 10`)

Sent at 10 Hz by the Pi to each board. Upon receiving a Pi `HEARTBEAT`, the MCU immediately transmits a `HEARTBEAT` reply echoing `sender_micros` in `echo_micros` (and also sends a 10 Hz autonomous heartbeat when the Pi is silent). The Pi uses `(t_pi_tx, t_pi_rx, mcu_sender_micros)` in a sliding-window minimum-RTT filter to estimate one-way link latency and MCU-to-Pi clock offset.

| Offset | Type | Field | Units / Notes |
| ---: | --- | --- | --- |
| 0 | `uint8` | `version` | Protocol version (`1`). |
| 1 | `uint8` | `node_id` | `0x00` = Pi, `0x01` = Board A, `0x02` = Board B. |
| 2 | `uint32` | `sender_micros` | Sender monotonic clock in microseconds (`micros()`, wraps modulo `2^32`). |
| 6 | `uint32` | `echo_micros` | Latest `sender_micros` received from the peer (`0` before first RX). |

### 4.2 `CMD` (`type = 0x10`, `len = 8`)

Wheel velocity setpoints from Pi `base_driver` to Board A after clamping, acceleration ramping, and differential-drive conversion. Board A zeroes PWM if no valid `CMD` or `HEARTBEAT` arrives within `watchdog_timeout_ms` (`250 ms` default).

| Offset | Type | Field | Units / Notes |
| ---: | --- | --- | --- |
| 0 | `float32` | `left_ticks_s` | Target left wheel encoder count rate (counts/s, signed). |
| 4 | `float32` | `right_ticks_s` | Target right wheel encoder count rate (counts/s, signed). |

### 4.3 `STATE` (`type = 0x11`, `len = 48`)

Motion and IMU telemetry sent by Board A at 50 Hz.

| Offset | Type | Field | Units / Notes |
| ---: | --- | --- | --- |
| 0 | `uint32` | `mcu_micros` | Board A `micros()` timestamp when sampled. |
| 4 | `int32` | `enc_left` | Cumulative signed 4x quadrature counts, left wheel. |
| 8 | `int32` | `enc_right` | Cumulative signed 4x quadrature counts, right wheel. |
| 12 | `float32` | `vel_left_ticks_s` | Filtered left encoder velocity (counts/s). |
| 16 | `float32` | `vel_right_ticks_s` | Filtered right encoder velocity (counts/s). |
| 20 | `float32` | `gyro_x_rad_s` | BNO085 raw calibrated angular rate X (rad/s). |
| 24 | `float32` | `gyro_y_rad_s` | BNO085 raw calibrated angular rate Y (rad/s). |
| 28 | `float32` | `gyro_z_rad_s` | BNO085 raw calibrated angular rate Z (rad/s). |
| 32 | `float32` | `accel_x_mps2` | BNO085 linear acceleration including gravity X (m/s^2). |
| 36 | `float32` | `accel_y_mps2` | BNO085 linear acceleration including gravity Y (m/s^2). |
| 40 | `float32` | `accel_z_mps2` | BNO085 linear acceleration including gravity Z (m/s^2). |
| 44 | `uint16` | `flags` | Bit0=`ARMED`, Bit1=`ESTOP_LATCHED`, Bit2=`WATCHDOG_TIMEOUT`, Bit3=`IMU_OK`, Bit4=`FAULT_ACTIVE`, Bit5=`MOVING`. |
| 46 | `uint16` | `battery_mv` | Battery supply voltage in millivolts (`12450` = `12.450 V`). |

### 4.4 `SENSORS` (`type = 0x20`, `len = 36`)

Gas ADC, ambient temperature, and 4x VL53L1X ToF telemetry sent by Board B at 20 Hz.

- Gas channel index order: `[0 = MQ-4, 1 = MQ-7, 2 = MQ-136, 3 = AO-03]`.
- ToF channel index order: `[0 = cliff_left, 1 = cliff_right, 2 = fwd_left, 3 = fwd_right]`.

| Offset | Type | Field | Units / Notes |
| ---: | --- | --- | --- |
| 0 | `uint32` | `mcu_micros` | Board B `micros()` timestamp when sampled. |
| 4 | `uint16[4]` | `adc_raw` | Oversampled 12-bit raw ADC counts (`0..4095`) for the 4 gas channels. |
| 12 | `uint16[4]` | `adc_mv` | Calibrated ESP32-S3 ADC pin voltage in mV (`0..3300`) before divider gain. |
| 20 | `int16` | `temp_centi_c` | MCP9808 temperature in `0.01 degC` (`2375` = `23.75 degC`; `-32768` = read error). |
| 22 | `uint16[4]` | `tof_range_mm` | VL53L1X range in mm (`0xFFFF` = offline/invalid). |
| 30 | `uint8[4]` | `tof_status` | VL53L1X range status: `0`=valid, `1`=sigma, `2`=signal, `4`=out-of-bounds, `7`=wrap, `0xFE`=timeout, `0xFF`=I2C offline. |
| 34 | `uint16` | `sensor_flags` | Error bitmask: Bit0=`ADC_MQ4`, Bit1=`ADC_MQ7`, Bit2=`ADC_MQ136`, Bit3=`ADC_AO03`, Bit4=`MCP9808`, Bit5=`TOF_CLIFF_L`, Bit6=`TOF_CLIFF_R`, Bit7=`TOF_FWD_L`, Bit8=`TOF_FWD_R`, Bit9=`I2C_BUS`. |

### 4.5 `CONFIG` (`type = 0x30`, `len = 24`)

Configures Board A closed-loop wheel controller parameters at link startup and before arming.

| Offset | Type | Field | Units / Notes |
| ---: | --- | --- | --- |
| 0 | `float32` | `kp` | Proportional gain (duty per normalised speed error). |
| 4 | `float32` | `ki` | Integral gain (1/s). |
| 8 | `float32` | `kf` | Feedforward gain (duty per normalised target speed). |
| 12 | `float32` | `max_accel_ticks_s2` | Inner-loop acceleration ramp limit (counts/s^2). |
| 16 | `float32` | `deadband_pwm` | Static-friction deadband duty offset (`0.0 .. 0.30`). |
| 20 | `uint16` | `watchdog_timeout_ms` | Command/heartbeat timeout before PWM zeroes (`250 ms` default, min `50 ms`). |
| 22 | `uint8` | `enable_closed_loop` | `1` = PI + feedforward, `0` = open-loop feedforward only. |
| 23 | `uint8` | `reserved` | Set to `0`. |

### 4.6 `ARM_ESTOP` (`type = 0x40`, `len = 2`)

Controls motor arming and software emergency-stop latching on Board A.

| Offset | Type | Field | Units / Notes |
| ---: | --- | --- | --- |
| 0 | `uint8` | `action` | `0x00` = `DISARM`, `0x01` = `ARM`, `0xFF` = `ESTOP` (latches until `ARM` with `clear_latched=1`). |
| 1 | `uint8` | `clear_latched` | `1` = clear latched software estop and watchdog flags when arming; `0` = keep existing latch. |

### 4.7 `FAULT` (`type = 0x50`, `len = 10`)

Asynchronous fault report emitted by Board A or Board B on fault transitions and at 2 Hz while a hardware fault remains active.

| Offset | Type | Field | Units / Notes |
| ---: | --- | --- | --- |
| 0 | `uint8` | `node_id` | `0x01` = Board A, `0x02` = Board B. |
| 1 | `uint8` | `severity` | `1` = `WARN`, `2` = `ERROR` (auto-disarms driver), `3` = `CRITICAL` (latches disarm). |
| 2 | `uint16` | `fault_code` | Bitmask: `0x0001`=watchdog, `0x0002`=estop, `0x0004`=IMU fail, `0x0008`=encoder fail, `0x0010`=undervolt, `0x0020`=I2C sensor fail, `0x0040`=CRC burst. |
| 4 | `uint16` | `detail` | Auxiliary subcode (for example, `sensor_flags` on Board B or timeout ms on Board A). |
| 6 | `uint32` | `mcu_micros` | MCU `micros()` timestamp of the fault event. |

## 5. Golden Test Vectors

Canonical wire hex vectors for all message types and negative parser cases are generated by `tools/gen_protocol_vectors.py` into `config/hw/protocol_golden_vectors.json` (copied identically to `firmware/common/protocol_golden_vectors.json` on the `firmware-cad` branch) and verified in CI by both `pytest` and `pio test -e native`.
