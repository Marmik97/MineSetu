# MineSetu Firmware Branch (`firmware-cad`)

This branch holds the PlatformIO (ESP32-S3, Arduino framework) microcontroller firmware for the tracked mine-exploration rover:

- `firmware/board_a_motion/` — Board A motion controller (hardware `PCNT` quadrature decoding, 100 Hz low-pass velocity estimate + PI + feedforward + ramp, 20 kHz `PWM + DIR` for Cytron MDDS5, 100 Hz BNO085 6-DOF IMU on `0x4A`, 50 Hz `STATE`, 250 ms watchdog, arm/disarm and latched e-stop).
- `firmware/board_b_sense/` — Board B sensor controller (16x oversampled ADC reads for MQ-4, constant-5 V MQ-7, MQ-136, and ASAIR AO-03 O2, MCP9808 I2C temperature, 4x VL53L1X ToF with sequential `XSHUT` address assignment in Short mode, 20 Hz `SENSORS`, and per-sensor error flags).
- `firmware/common/` — Shared header-only binary protocol v1 (`mcu_protocol.h`) and canonical golden test vectors (`protocol_golden_vectors.json`) shared with the ROS 2 Humble driver on branch `hardware`.
- `firmware/build_all.sh` — CI script running host native unit tests (`pio test -e native`) and full ESP32-S3 builds (`pio run -e esp32s3`) for both boards.

See [firmware/README.md](firmware/README.md) for full pin tables, 5 V gas sensor voltage-divider wiring notes, native test instructions, and build/flash commands.

## Status

- Both `board_a_motion` and `board_b_sense` compile cleanly with `pio run -e esp32s3` and pass all host native unit tests (`pio test -e native`).
- Neither firmware image has been flashed or tested on physical hardware yet.
- No CAD binaries are stored in this repository.
