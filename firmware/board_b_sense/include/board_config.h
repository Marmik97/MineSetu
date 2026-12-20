#ifndef MINESETU_BOARD_B_CONFIG_H_
#define MINESETU_BOARD_B_CONFIG_H_

// Board B (Sensing: MQ-4, MQ-7 constant-5V, MQ-136, ASAIR AO-03 O2 on ADC1 + MCP9808 + 4x VL53L1X via XSHUT).
// EVERY pin assignment, I2C address, oversampling count, and timing constant below is ASSUMED and must be
// verified against the physical Board B PCB/harness before power-up (see docs/CALIBRATION.md).

#include <stdint.h>

namespace board_b_cfg {

// Pi <-> Board B UART link (Serial1 on dedicated GPIO pins)
static constexpr uint32_t PI_UART_BAUD = 921600;         // ASSUMED 921600 8N1
static constexpr int PIN_PI_UART_RX = 18;                // ASSUMED ESP32-S3 GPIO18 <- Pi 5 UART2 TX (GPIO4)
static constexpr int PIN_PI_UART_TX = 17;                // ASSUMED ESP32-S3 GPIO17 -> Pi 5 UART2 RX (GPIO5)

// 4x Gas ADC channels on ESP32-S3 ADC1 (12-bit, ADC_11db attenuation: 0..3.1 V calibrated range)
// Channel order in MSG_SENSORS: [0 = MQ-4 CH4, 1 = MQ-7 CO (constant 5V), 2 = MQ-136 H2S, 3 = AO-03 O2]
// IMPORTANT: 5 V MQ outputs MUST pass through external resistor dividers (e.g. 10 kOhm top / 15 kOhm bottom)
// so ESP32-S3 GPIO voltage never exceeds 3.3 V!
static constexpr int PIN_ADC_MQ4 = 4;                    // ASSUMED GPIO4 (ADC1_CH3) <- MQ-4 divided output
static constexpr int PIN_ADC_MQ7 = 5;                    // ASSUMED GPIO5 (ADC1_CH4) <- MQ-7 divided output (constant 5V heater)
static constexpr int PIN_ADC_MQ136 = 6;                  // ASSUMED GPIO6 (ADC1_CH5) <- MQ-136 divided output
static constexpr int PIN_ADC_AO03 = 7;                   // ASSUMED GPIO7 (ADC1_CH6) <- AO-03 TIA 0..3.0 V output
static constexpr int GAS_ADC_PINS[4] = {
    PIN_ADC_MQ4,
    PIN_ADC_MQ7,
    PIN_ADC_MQ136,
    PIN_ADC_AO03,
};

static constexpr uint8_t ADC_OVERSAMPLE_COUNT = 16;      // ASSUMED 16x oversampling + averaging per 20 Hz cycle
static constexpr uint16_t ADC_FAULT_LOW_MV = 10;         // ASSUMED < 10 mV indicates shorted/open pull-down fault
static constexpr uint16_t ADC_FAULT_HIGH_MV = 3260;      // ASSUMED > 3260 mV indicates rail saturation / divider fault

// Shared I2C0 bus for MCP9808 and 4x VL53L1X ToF rangefinders
static constexpr int PIN_I2C_SDA = 8;                    // ASSUMED GPIO8 -> I2C SDA
static constexpr int PIN_I2C_SCL = 9;                    // ASSUMED GPIO9 -> I2C SCL
static constexpr uint32_t I2C_CLOCK_HZ = 400000;         // ASSUMED 400 kHz Fast-Mode I2C

// Microchip MCP9808 ambient temperature sensor
static constexpr uint8_t MCP9808_I2C_ADDR = 0x18;        // ASSUMED MCP9808 address (A2=A1=A0=GND)

// 4x ST VL53L1X ToF sensors with individual XSHUT GPIO pins for boot-time I2C address assignment.
// Channel order in MSG_SENSORS matches URDF / config/hw/driver_hw.yaml:
//   [0 = cliff_left, 1 = cliff_right, 2 = fwd_left, 3 = fwd_right]
static constexpr int PIN_XSHUT_CLIFF_LEFT = 10;          // ASSUMED GPIO10 -> tof_cliff_left XSHUT
static constexpr int PIN_XSHUT_CLIFF_RIGHT = 11;         // ASSUMED GPIO11 -> tof_cliff_right XSHUT
static constexpr int PIN_XSHUT_FWD_LEFT = 12;            // ASSUMED GPIO12 -> tof_fwd_left XSHUT
static constexpr int PIN_XSHUT_FWD_RIGHT = 13;           // ASSUMED GPIO13 -> tof_fwd_right XSHUT
static constexpr int TOF_XSHUT_PINS[4] = {
    PIN_XSHUT_CLIFF_LEFT,
    PIN_XSHUT_CLIFF_RIGHT,
    PIN_XSHUT_FWD_LEFT,
    PIN_XSHUT_FWD_RIGHT,
};

static constexpr uint8_t TOF_I2C_ADDR_CLIFF_LEFT = 0x30; // ASSUMED assigned 7-bit I2C address
static constexpr uint8_t TOF_I2C_ADDR_CLIFF_RIGHT = 0x31;// ASSUMED assigned 7-bit I2C address
static constexpr uint8_t TOF_I2C_ADDR_FWD_LEFT = 0x32;   // ASSUMED assigned 7-bit I2C address
static constexpr uint8_t TOF_I2C_ADDR_FWD_RIGHT = 0x33;  // ASSUMED assigned 7-bit I2C address
static constexpr uint8_t TOF_I2C_ADDRS[4] = {
    TOF_I2C_ADDR_CLIFF_LEFT,
    TOF_I2C_ADDR_CLIFF_RIGHT,
    TOF_I2C_ADDR_FWD_LEFT,
    TOF_I2C_ADDR_FWD_RIGHT,
};

static constexpr uint32_t TOF_TIMING_BUDGET_US = 33000;  // ASSUMED 33 ms timing budget in Short distance mode
static constexpr uint32_t TOF_INTER_MEAS_MS = 50;        // 50 ms (20 Hz) continuous ranging period
static constexpr uint16_t TOF_READ_TIMEOUT_MS = 120;     // Non-blocking stale threshold before flagging timeout

// Telemetry timing
static constexpr uint32_t SENSORS_RATE_HZ = 20;          // 20 Hz MSG_SENSORS frame TX
static constexpr uint32_t HEARTBEAT_RATE_HZ = 10;        // 10 Hz MSG_HEARTBEAT frame TX
static constexpr uint32_t TEMP_POLL_PERIOD_MS = 250;     // 4 Hz MCP9808 temperature poll (matches 250 ms 12-bit conv)

}  // namespace board_b_cfg

#endif  // MINESETU_BOARD_B_CONFIG_H_
