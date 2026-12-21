# ESP32 wiring (matches `firmware/esp32_base/esp32_base.ino`)

**Real sensor list (confirmed by the team, 2026-12-16):** MQ-4, MQ-7, AO-03, MQ-136, MCP9808,
BNO085. The firmware file as it stands still has the *old* sensor list (MQ-4 / MQ-7 / analog O2 /
PMS5003 / DHT22 / magnetometer) -- **that code has not been rewritten yet.** The table below is
the wiring for the real parts; don't wire PMS5003/DHT22, they're not on this rover.

| Function | ESP32 pin | Notes |
|---|---|---|
| Left motor PWM / DIR | 25 / 26 | Cytron MDD10A-style driver. For BTS7960 set `MOTOR_DRIVER` and use them as RPWM / LPWM |
| Right motor PWM / DIR | 27 / 14 | Flip `R_INVERT` if the right side runs backwards |
| Left encoder A / B | 34 / 35 | Input-only pins: add 10 kΩ pull-ups to 3.3 V. Use 5 V encoders through a level shifter |
| Right encoder A / B | 36 / 39 | same |
| MQ-4 (methane) AO | 32 (ADC1) | Through a divider -- MQ boards output up to 5 V, the ESP32 ADC max is 3.3 V |
| MQ-7 (CO) AO | 33 (ADC1) | same. The MQ-7 also needs its 5 V / 1.4 V heater cycle for accurate CO |
| AO-03 (O₂, Winsen) analog out | 4 (ADC2) | This sensor outputs a small mV signal directly proportional to O₂% -- needs its own amplifier stage per the AO-03 datasheet before the ESP32 ADC |
| MQ-136 (H₂S) AO | 2 (ADC2) | Same divider rule as the other MQ sensors. GPIO2 also drives some boards' onboard LED -- check your board's silkscreen before wiring |
| MCP9808 (temperature) | SDA 21, SCL 22 (I²C) | Default address `0x18`. Digital, no divider needed |
| BNO085 (IMU) | SDA 21, SCL 22 (I²C) | Shares the bus with the MCP9808 at a different address (`0x4A`/`0x4B` depending on the `ADR` pin). Mount away from the motors and the steel chassis as much as the build allows |
| Battery divider | 15 (ADC2) | e.g. 100 k / 10 k for a 6S pack (`BATT_DIVIDER = 11`) |

Power: motors on the battery through the driver. Pi through a 5 V 5 A+ buck (Pi 5 draws more than
a Pi 4 under load). ESP32 from the Pi's USB, or its own 5 V regulator if the Pi's USB can't spare
the current once the IMU/gas sensors are also drawing from it.

Keep **one common ground** across the battery, both drivers, the Pi, the ESP32 and every sensor --
a floating ground is the single most common cause of noisy ADC readings and random resets on a
rover this size. Put a physical E-stop switch in series with the motor supply; the software E-stop
is not a substitute for it. Nothing on the rover stops it before an obstacle: the driver has to.
