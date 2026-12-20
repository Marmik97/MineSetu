// ESP32-S3 Board B (Sensing) firmware:
//   - 4x Gas ADC channels (MQ-4, MQ-7 constant 5V, MQ-136, AO-03) with 16x oversampling & averaging
//   - Microchip MCP9808 I2C ambient temperature sensor
//   - 4x ST VL53L1X I2C ToF sensors with sequential XSHUT address assignment & Short distance mode
//   - MSG_SENSORS at 20 Hz, MSG_HEARTBEAT at 10 Hz (+ immediate echo), per-sensor error flags & MSG_FAULT

#include <Arduino.h>
#include <Adafruit_MCP9808.h>
#include <VL53L1X.h>
#include <Wire.h>

#include "board_config.h"
#include "mcu_protocol.h"
#include "sense_helpers.h"

namespace {

HardwareSerial& g_pi_uart = Serial1;
mcu_proto::FrameParser g_parser;
uint8_t g_tx_seq = 0;
uint32_t g_last_pi_echo_us = 0;

Adafruit_MCP9808 g_mcp9808;
bool g_mcp_online = false;
int16_t g_latest_temp_centi_c = mcu_proto::TEMP_INVALID_CENTI_C;

VL53L1X g_tofs[4];
bool g_tof_online[4] = {false, false, false, false};
uint16_t g_tof_range_mm[4] = {
    mcu_proto::TOF_INVALID_MM,
    mcu_proto::TOF_INVALID_MM,
    mcu_proto::TOF_INVALID_MM,
    mcu_proto::TOF_INVALID_MM,
};
uint8_t g_tof_status[4] = {
    mcu_proto::TOF_STATUS_I2C_ERROR,
    mcu_proto::TOF_STATUS_I2C_ERROR,
    mcu_proto::TOF_STATUS_I2C_ERROR,
    mcu_proto::TOF_STATUS_I2C_ERROR,
};
uint32_t g_tof_last_rx_ms[4] = {0, 0, 0, 0};

uint32_t g_last_sensors_us = 0;
uint32_t g_last_hb_us = 0;
uint32_t g_last_temp_ms = 0;
uint32_t g_last_fault_ms = 0;

void send_packet(uint8_t msg_type, const uint8_t* payload, uint8_t len) {
  uint8_t wire[mcu_proto::MAX_FRAME_LEN];
  const size_t n = mcu_proto::encode_frame(msg_type, g_tx_seq++, payload, len, wire, sizeof(wire));
  if (n > 0) {
    g_pi_uart.write(wire, n);
  }
}

void send_heartbeat(uint32_t now_us) {
  mcu_proto::HeartbeatMsg hb{};
  hb.version = mcu_proto::PROTO_VERSION;
  hb.node_id = mcu_proto::NODE_BOARD_B_SENSE;
  hb.sender_micros = now_us;
  hb.echo_micros = g_last_pi_echo_us;
  uint8_t p[mcu_proto::LEN_HEARTBEAT];
  hb.pack(p);
  send_packet(mcu_proto::MSG_HEARTBEAT, p, mcu_proto::LEN_HEARTBEAT);
  g_last_hb_us = now_us;
}

void send_fault(uint8_t severity, uint16_t code, uint16_t detail) {
  mcu_proto::FaultMsg flt{};
  flt.node_id = mcu_proto::NODE_BOARD_B_SENSE;
  flt.severity = severity;
  flt.fault_code = code;
  flt.detail = detail;
  flt.mcu_micros = micros();
  uint8_t p[mcu_proto::LEN_FAULT];
  flt.pack(p);
  send_packet(mcu_proto::MSG_FAULT, p, mcu_proto::LEN_FAULT);
}

void init_vl53l1x_array() {
  // 1. Hold all 4 XSHUT pins LOW so every VL53L1X resets to power-down
  for (size_t i = 0; i < 4; ++i) {
    pinMode(board_b_cfg::TOF_XSHUT_PINS[i], OUTPUT);
    digitalWrite(board_b_cfg::TOF_XSHUT_PINS[i], LOW);
  }
  delay(15);

  // 2. Bring each sensor out of reset one at a time, assign its unique I2C address, and select Short mode
  const uint32_t boot_ms = millis();
  for (size_t i = 0; i < 4; ++i) {
    digitalWrite(board_b_cfg::TOF_XSHUT_PINS[i], HIGH);
    delay(10);

    g_tofs[i].setBus(&Wire);
    g_tofs[i].setTimeout(40);
    if (!g_tofs[i].init()) {
      g_tof_online[i] = false;
      g_tof_range_mm[i] = mcu_proto::TOF_INVALID_MM;
      g_tof_status[i] = mcu_proto::TOF_STATUS_I2C_ERROR;
      continue;
    }
    g_tofs[i].setAddress(board_b_cfg::TOF_I2C_ADDRS[i]);
    g_tofs[i].setDistanceMode(VL53L1X::Short);
    g_tofs[i].setMeasurementTimingBudget(board_b_cfg::TOF_TIMING_BUDGET_US);
    g_tofs[i].startContinuous(board_b_cfg::TOF_INTER_MEAS_MS);
    g_tof_online[i] = true;
    g_tof_last_rx_ms[i] = boot_ms;
  }
}

void poll_vl53l1x_nonblocking(uint32_t now_ms) {
  for (size_t i = 0; i < 4; ++i) {
    if (!g_tof_online[i]) continue;
    if (g_tofs[i].dataReady()) {
      g_tofs[i].read(false);
      g_tof_range_mm[i] = g_tofs[i].ranging_data.range_mm;
      g_tof_status[i] = static_cast<uint8_t>(g_tofs[i].ranging_data.range_status);
      g_tof_last_rx_ms[i] = now_ms;
    } else if ((now_ms - g_tof_last_rx_ms[i]) > board_b_cfg::TOF_READ_TIMEOUT_MS) {
      g_tof_range_mm[i] = mcu_proto::TOF_INVALID_MM;
      g_tof_status[i] = mcu_proto::TOF_STATUS_TIMEOUT;
    }
  }
}

void poll_mcp9808(uint32_t now_ms) {
  if ((now_ms - g_last_temp_ms) < board_b_cfg::TEMP_POLL_PERIOD_MS) return;
  g_last_temp_ms = now_ms;
  if (!g_mcp_online) {
    g_latest_temp_centi_c = mcu_proto::TEMP_INVALID_CENTI_C;
    return;
  }
  const float tc = g_mcp9808.readTempC();
  g_latest_temp_centi_c = sense_helpers::encode_temp_centi_c(tc, !isnan(tc));
}

void sample_gas_adcs(uint16_t out_raw[4], uint16_t out_mv[4], uint16_t* inout_flags) {
  uint16_t raw_buf[board_b_cfg::ADC_OVERSAMPLE_COUNT];
  uint16_t mv_buf[board_b_cfg::ADC_OVERSAMPLE_COUNT];

  for (size_t ch = 0; ch < 4; ++ch) {
    const int pin = board_b_cfg::GAS_ADC_PINS[ch];
    for (uint8_t s = 0; s < board_b_cfg::ADC_OVERSAMPLE_COUNT; ++s) {
      raw_buf[s] = static_cast<uint16_t>(analogRead(pin));
      mv_buf[s] = static_cast<uint16_t>(analogReadMilliVolts(pin));
    }
    const auto avg = sense_helpers::average_adc_samples(
        raw_buf, mv_buf, board_b_cfg::ADC_OVERSAMPLE_COUNT);
    out_raw[ch] = avg.mean_raw;
    out_mv[ch] = avg.mean_mv;
    if (avg.rail_fault) {
      *inout_flags |= sense_helpers::adc_error_bit(ch);
    }
  }
}

void poll_pi_uart() {
  mcu_proto::DecodedFrame frame{};
  while (g_pi_uart.available() > 0) {
    const uint8_t b = static_cast<uint8_t>(g_pi_uart.read());
    if (!g_parser.feed_byte(b, &frame)) continue;
    if (frame.msg_type == mcu_proto::MSG_HEARTBEAT) {
      mcu_proto::HeartbeatMsg hb{};
      if (mcu_proto::HeartbeatMsg::unpack(frame.payload, frame.len, &hb)) {
        g_last_pi_echo_us = hb.sender_micros;
        send_heartbeat(micros());
      }
    }
  }
}

}  // namespace

void setup() {
  analogReadResolution(12);
  for (size_t ch = 0; ch < 4; ++ch) {
    analogSetPinAttenuation(board_b_cfg::GAS_ADC_PINS[ch], ADC_11db);
  }

  g_pi_uart.begin(
      board_b_cfg::PI_UART_BAUD,
      SERIAL_8N1,
      board_b_cfg::PIN_PI_UART_RX,
      board_b_cfg::PIN_PI_UART_TX);

  Wire.begin(board_b_cfg::PIN_I2C_SDA, board_b_cfg::PIN_I2C_SCL, board_b_cfg::I2C_CLOCK_HZ);

  init_vl53l1x_array();

  g_mcp_online = g_mcp9808.begin(board_b_cfg::MCP9808_I2C_ADDR, &Wire);
  if (g_mcp_online) {
    g_mcp9808.setResolution(3);  // 0.0625 degC (12-bit, 250 ms conversion)
    g_mcp9808.wake();
  }

  const uint32_t now_us = micros();
  g_last_sensors_us = now_us;
  g_last_hb_us = now_us;
}

void loop() {
  poll_pi_uart();

  const uint32_t now_ms = millis();
  poll_vl53l1x_nonblocking(now_ms);
  poll_mcp9808(now_ms);

  const uint32_t now_us = micros();

  // 20 Hz MSG_SENSORS frame TX
  constexpr uint32_t kSensPeriodUs = 1000000u / board_b_cfg::SENSORS_RATE_HZ;
  if ((now_us - g_last_sensors_us) >= kSensPeriodUs) {
    g_last_sensors_us = now_us;

    mcu_proto::SensorsMsg msg{};
    msg.mcu_micros = now_us;
    uint16_t err_flags = 0;

    sample_gas_adcs(msg.adc_raw, msg.adc_mv, &err_flags);

    msg.temp_centi_c = g_latest_temp_centi_c;
    if (!g_mcp_online || g_latest_temp_centi_c == mcu_proto::TEMP_INVALID_CENTI_C) {
      err_flags |= mcu_proto::SENS_ERR_MCP9808;
    }

    for (size_t i = 0; i < 4; ++i) {
      msg.tof_range_mm[i] = g_tof_range_mm[i];
      msg.tof_status[i] = g_tof_status[i];
      if (!g_tof_online[i] ||
          g_tof_status[i] == mcu_proto::TOF_STATUS_I2C_ERROR ||
          g_tof_status[i] == mcu_proto::TOF_STATUS_TIMEOUT) {
        err_flags |= sense_helpers::tof_error_bit(i);
      }
    }
    msg.sensor_flags = err_flags;

    uint8_t p[mcu_proto::LEN_SENSORS];
    msg.pack(p);
    send_packet(mcu_proto::MSG_SENSORS, p, mcu_proto::LEN_SENSORS);

    if (err_flags != 0 && (now_ms - g_last_fault_ms) >= 500u) {
      g_last_fault_ms = now_ms;
      send_fault(mcu_proto::FAULT_SEV_WARN, mcu_proto::FAULT_CODE_I2C_SENSOR, err_flags);
    }
  }

  // 10 Hz autonomous HEARTBEAT fallback
  constexpr uint32_t kHbPeriodUs = 1000000u / board_b_cfg::HEARTBEAT_RATE_HZ;
  if ((now_us - g_last_hb_us) >= kHbPeriodUs) {
    send_heartbeat(now_us);
  }
}
