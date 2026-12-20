// ESP32-S3 Board A (Motion) firmware:
//   - Hardware PCNT 4x quadrature encoder decoding (ESP-IDF 5 pulse_cnt & legacy 2.x compatible)
//   - 100 Hz low-pass velocity estimator + per-wheel PI + feedforward + accel ramp + deadband
//   - 20 kHz PWM + DIR sign-magnitude drive for Cytron MDDS5
//   - BNO085 6-DOF gyro + accel at 100 Hz over I2C (0x4A)
//   - STATE telemetry at 50 Hz, HEARTBEAT at 10 Hz (+ immediate echo), 250 ms watchdog, ARM/ESTOP/FAULT

#include <Arduino.h>
#include <Adafruit_BNO08x.h>
#include <Wire.h>
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
#include <driver/pulse_cnt.h>
#else
#include <driver/pcnt.h>
#endif

#include "board_config.h"
#include "mcu_protocol.h"
#include "motion_control.h"

namespace {

HardwareSerial& g_pi_uart = Serial1;
mcu_proto::FrameParser g_parser;
motion_ctrl::MotionSupervisor g_sup;
uint8_t g_tx_seq = 0;
uint32_t g_last_pi_echo_us = 0;

// 32-bit encoder accumulators backed by ESP32-S3 hardware PCNT units
class PcntQuadratureChannel {
 public:
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  void begin(int /*unit_idx*/, int pin_a, int pin_b, int8_t sign) {
    sign_ = sign;
    pcnt_unit_config_t ucfg{};
    ucfg.low_limit = -30000;
    ucfg.high_limit = 30000;
    if (pcnt_new_unit(&ucfg, &unit_) != ESP_OK) {
      ok_ = false;
      return;
    }

    pcnt_glitch_filter_config_t fcfg{};
    fcfg.max_glitch_ns = board_a_cfg::PCNT_GLITCH_FILTER_NS;
    pcnt_unit_set_glitch_filter(unit_, &fcfg);

    pcnt_chan_config_t c0{};
    c0.edge_gpio_num = pin_a;
    c0.level_gpio_num = pin_b;
    pcnt_new_channel(unit_, &c0, &ch0_);
    pcnt_channel_set_edge_action(ch0_, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(ch0_, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_chan_config_t c1{};
    c1.edge_gpio_num = pin_b;
    c1.level_gpio_num = pin_a;
    pcnt_new_channel(unit_, &c1, &ch1_);
    pcnt_channel_set_edge_action(ch1_, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(ch1_, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_unit_enable(unit_);
    pcnt_unit_clear_count(unit_);
    pcnt_unit_start(unit_);
    ok_ = true;
  }

  int32_t sample_delta() {
    if (!ok_ || unit_ == nullptr) return 0;
    int raw_cnt = 0;
    pcnt_unit_get_count(unit_, &raw_cnt);
    pcnt_unit_clear_count(unit_);
    const int32_t delta = static_cast<int32_t>(raw_cnt) * static_cast<int32_t>(sign_);
    total_counts_ += delta;
    return delta;
  }

  bool ok() const { return ok_; }

 private:
  pcnt_unit_handle_t unit_ = nullptr;
  pcnt_channel_handle_t ch0_ = nullptr;
  pcnt_channel_handle_t ch1_ = nullptr;
  int8_t sign_ = 1;
  bool ok_ = false;
  int32_t total_counts_ = 0;
#else
  void begin(int unit_idx, int pin_a, int pin_b, int8_t sign) {
    unit_ = static_cast<pcnt_unit_t>(unit_idx);
    sign_ = sign;

    pcnt_config_t ch0{};
    ch0.pulse_gpio_num = pin_a;
    ch0.ctrl_gpio_num = pin_b;
    ch0.channel = PCNT_CHANNEL_0;
    ch0.unit = unit_;
    ch0.pos_mode = PCNT_COUNT_DEC;
    ch0.neg_mode = PCNT_COUNT_INC;
    ch0.lctrl_mode = PCNT_MODE_REVERSE;
    ch0.hctrl_mode = PCNT_MODE_KEEP;
    ch0.counter_h_lim = 30000;
    ch0.counter_l_lim = -30000;
    pcnt_unit_config(&ch0);

    pcnt_config_t ch1{};
    ch1.pulse_gpio_num = pin_b;
    ch1.ctrl_gpio_num = pin_a;
    ch1.channel = PCNT_CHANNEL_1;
    ch1.unit = unit_;
    ch1.pos_mode = PCNT_COUNT_INC;
    ch1.neg_mode = PCNT_COUNT_DEC;
    ch1.lctrl_mode = PCNT_MODE_REVERSE;
    ch1.hctrl_mode = PCNT_MODE_KEEP;
    ch1.counter_h_lim = 30000;
    ch1.counter_l_lim = -30000;
    pcnt_unit_config(&ch1);

    pcnt_set_filter_value(unit_, board_a_cfg::PCNT_GLITCH_FILTER_APB);
    pcnt_filter_enable(unit_);
    pcnt_counter_pause(unit_);
    pcnt_counter_clear(unit_);
    pcnt_counter_resume(unit_);
    ok_ = true;
  }

  int32_t sample_delta() {
    int16_t raw_cnt = 0;
    pcnt_get_counter_value(unit_, &raw_cnt);
    pcnt_counter_clear(unit_);
    const int32_t delta = static_cast<int32_t>(raw_cnt) * static_cast<int32_t>(sign_);
    total_counts_ += delta;
    return delta;
  }

  bool ok() const { return ok_; }

 private:
  pcnt_unit_t unit_ = PCNT_UNIT_0;
  int8_t sign_ = 1;
  bool ok_ = false;
  int32_t total_counts_ = 0;
#endif

 public:
  int32_t total_counts() const { return total_counts_; }
};

PcntQuadratureChannel g_enc_left;
PcntQuadratureChannel g_enc_right;

// BNO085 state
Adafruit_BNO08x g_bno(board_a_cfg::PIN_BNO085_RESET);
sh2_SensorValue_t g_imu_val;
bool g_imu_ok = false;
float g_gyro_rad_s[3] = {0.0f, 0.0f, 0.0f};
float g_accel_mps2[3] = {0.0f, 0.0f, 0.0f};

// Timing markers
uint32_t g_last_ctrl_us = 0;
uint32_t g_last_state_us = 0;
uint32_t g_last_hb_us = 0;
uint32_t g_last_fault_tx_ms = 0;
uint16_t g_active_fault_mask = 0;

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
  hb.node_id = mcu_proto::NODE_BOARD_A_MOTION;
  hb.sender_micros = now_us;
  hb.echo_micros = g_last_pi_echo_us;
  uint8_t p[mcu_proto::LEN_HEARTBEAT];
  hb.pack(p);
  send_packet(mcu_proto::MSG_HEARTBEAT, p, mcu_proto::LEN_HEARTBEAT);
  g_last_hb_us = now_us;
}

void send_fault(uint8_t severity, uint16_t code, uint16_t detail) {
  mcu_proto::FaultMsg flt{};
  flt.node_id = mcu_proto::NODE_BOARD_A_MOTION;
  flt.severity = severity;
  flt.fault_code = code;
  flt.detail = detail;
  flt.mcu_micros = micros();
  uint8_t p[mcu_proto::LEN_FAULT];
  flt.pack(p);
  send_packet(mcu_proto::MSG_FAULT, p, mcu_proto::LEN_FAULT);
}

void write_pwm_channels(uint32_t duty_l, uint32_t duty_r) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWriteChannel(board_a_cfg::LEDC_CH_LEFT, duty_l);
  ledcWriteChannel(board_a_cfg::LEDC_CH_RIGHT, duty_r);
#else
  ledcWrite(board_a_cfg::LEDC_CH_LEFT, duty_l);
  ledcWrite(board_a_cfg::LEDC_CH_RIGHT, duty_r);
#endif
}

void apply_motor_hardware(const motion_ctrl::PwmDirOutput& l_out, const motion_ctrl::PwmDirOutput& r_out) {
  const bool dir_l = board_a_cfg::MOTOR_L_DIR_INVERT ? !l_out.forward : l_out.forward;
  const bool dir_r = board_a_cfg::MOTOR_R_DIR_INVERT ? !r_out.forward : r_out.forward;
  digitalWrite(board_a_cfg::PIN_MOTOR_L_DIR, dir_l ? HIGH : LOW);
  digitalWrite(board_a_cfg::PIN_MOTOR_R_DIR, dir_r ? HIGH : LOW);

  const uint32_t duty_l = static_cast<uint32_t>(
      lroundf(motion_ctrl::clampf(l_out.duty, 0.0f, 1.0f) * board_a_cfg::MOTOR_PWM_MAX_DUTY));
  const uint32_t duty_r = static_cast<uint32_t>(
      lroundf(motion_ctrl::clampf(r_out.duty, 0.0f, 1.0f) * board_a_cfg::MOTOR_PWM_MAX_DUTY));
  write_pwm_channels(duty_l, duty_r);
}

bool enable_bno085_reports() {
  bool ok = g_bno.enableReport(SH2_GYROSCOPE_CALIBRATED, board_a_cfg::IMU_REPORT_INTERVAL_US);
  ok = g_bno.enableReport(SH2_ACCELEROMETER, board_a_cfg::IMU_REPORT_INTERVAL_US) && ok;
  return ok;
}

void poll_bno085() {
  if (!g_imu_ok) return;
  if (g_bno.wasReset()) {
    enable_bno085_reports();
  }
  while (g_bno.getSensorEvent(&g_imu_val)) {
    if (g_imu_val.sensorId == SH2_GYROSCOPE_CALIBRATED) {
      g_gyro_rad_s[0] = g_imu_val.un.gyroscope.x;
      g_gyro_rad_s[1] = g_imu_val.un.gyroscope.y;
      g_gyro_rad_s[2] = g_imu_val.un.gyroscope.z;
    } else if (g_imu_val.sensorId == SH2_ACCELEROMETER) {
      g_accel_mps2[0] = g_imu_val.un.accelerometer.x;
      g_accel_mps2[1] = g_imu_val.un.accelerometer.y;
      g_accel_mps2[2] = g_imu_val.un.accelerometer.z;
    }
  }
}

uint16_t read_battery_mv() {
  uint32_t acc_mv = 0;
  for (int i = 0; i < 4; ++i) {
    acc_mv += analogReadMilliVolts(board_a_cfg::PIN_BATTERY_ADC);
  }
  const float pin_mv = static_cast<float>(acc_mv) * 0.25f;
  const float bus_mv = pin_mv * board_a_cfg::BATTERY_DIVIDER_RATIO;
  if (bus_mv < 0.0f) return 0;
  if (bus_mv > 65000.0f) return 65000;
  return static_cast<uint16_t>(lroundf(bus_mv));
}

void poll_pi_uart() {
  mcu_proto::DecodedFrame frame{};
  while (g_pi_uart.available() > 0) {
    const uint8_t b = static_cast<uint8_t>(g_pi_uart.read());
    if (!g_parser.feed_byte(b, &frame)) continue;

    const uint32_t now_ms = millis();
    if (frame.msg_type == mcu_proto::MSG_HEARTBEAT) {
      mcu_proto::HeartbeatMsg hb{};
      if (mcu_proto::HeartbeatMsg::unpack(frame.payload, frame.len, &hb)) {
        g_last_pi_echo_us = hb.sender_micros;
        g_sup.on_heartbeat(now_ms);
        send_heartbeat(micros());
      }
    } else if (frame.msg_type == mcu_proto::MSG_CMD) {
      mcu_proto::CmdMsg cmd{};
      if (mcu_proto::CmdMsg::unpack(frame.payload, frame.len, &cmd)) {
        g_sup.on_cmd(cmd, now_ms);
      }
    } else if (frame.msg_type == mcu_proto::MSG_CONFIG) {
      mcu_proto::ConfigMsg cfg{};
      if (mcu_proto::ConfigMsg::unpack(frame.payload, frame.len, &cfg)) {
        g_sup.apply_config(cfg);
      }
    } else if (frame.msg_type == mcu_proto::MSG_ARM_ESTOP) {
      mcu_proto::ArmEstopMsg ae{};
      if (mcu_proto::ArmEstopMsg::unpack(frame.payload, frame.len, &ae)) {
        g_sup.on_arm_estop(ae, now_ms);
        if (!g_sup.armed()) {
          apply_motor_hardware({0.0f, true}, {0.0f, true});
        }
        if (ae.action == mcu_proto::ACTION_ESTOP) {
          send_fault(mcu_proto::FAULT_SEV_CRITICAL, mcu_proto::FAULT_CODE_ESTOP, 1);
        }
      }
    }
  }
}

}  // namespace

void setup() {
  // Force motor pins safe LOW immediately before configuring peripherals
  pinMode(board_a_cfg::PIN_MOTOR_L_DIR, OUTPUT);
  pinMode(board_a_cfg::PIN_MOTOR_R_DIR, OUTPUT);
  digitalWrite(board_a_cfg::PIN_MOTOR_L_DIR, LOW);
  digitalWrite(board_a_cfg::PIN_MOTOR_R_DIR, LOW);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttachChannel(
      board_a_cfg::PIN_MOTOR_L_PWM,
      board_a_cfg::MOTOR_PWM_FREQ_HZ,
      board_a_cfg::MOTOR_PWM_RES_BITS,
      board_a_cfg::LEDC_CH_LEFT);
  ledcAttachChannel(
      board_a_cfg::PIN_MOTOR_R_PWM,
      board_a_cfg::MOTOR_PWM_FREQ_HZ,
      board_a_cfg::MOTOR_PWM_RES_BITS,
      board_a_cfg::LEDC_CH_RIGHT);
#else
  ledcSetup(board_a_cfg::LEDC_CH_LEFT, board_a_cfg::MOTOR_PWM_FREQ_HZ, board_a_cfg::MOTOR_PWM_RES_BITS);
  ledcSetup(board_a_cfg::LEDC_CH_RIGHT, board_a_cfg::MOTOR_PWM_FREQ_HZ, board_a_cfg::MOTOR_PWM_RES_BITS);
  ledcAttachPin(board_a_cfg::PIN_MOTOR_L_PWM, board_a_cfg::LEDC_CH_LEFT);
  ledcAttachPin(board_a_cfg::PIN_MOTOR_R_PWM, board_a_cfg::LEDC_CH_RIGHT);
#endif
  write_pwm_channels(0, 0);

  analogReadResolution(12);
  analogSetPinAttenuation(board_a_cfg::PIN_BATTERY_ADC, ADC_11db);

  g_enc_left.begin(0, board_a_cfg::PIN_ENC_L_A, board_a_cfg::PIN_ENC_L_B, board_a_cfg::ENC_L_SIGN);
  g_enc_right.begin(1, board_a_cfg::PIN_ENC_R_A, board_a_cfg::PIN_ENC_R_B, board_a_cfg::ENC_R_SIGN);
  if (!g_enc_left.ok() || !g_enc_right.ok()) {
    g_active_fault_mask |= mcu_proto::FAULT_CODE_ENCODER_FAIL;
    g_sup.set_hw_fault(true);
  }

  g_pi_uart.begin(
      board_a_cfg::PI_UART_BAUD,
      SERIAL_8N1,
      board_a_cfg::PIN_PI_UART_RX,
      board_a_cfg::PIN_PI_UART_TX);

  Wire.begin(board_a_cfg::PIN_I2C_SDA, board_a_cfg::PIN_I2C_SCL, board_a_cfg::I2C_CLOCK_HZ);
  g_imu_ok = g_bno.begin_I2C(board_a_cfg::BNO085_I2C_ADDR, &Wire);
  if (g_imu_ok) {
    g_imu_ok = enable_bno085_reports();
  }
  if (!g_imu_ok) {
    g_active_fault_mask |= mcu_proto::FAULT_CODE_IMU_FAIL;
    send_fault(mcu_proto::FAULT_SEV_WARN, mcu_proto::FAULT_CODE_IMU_FAIL, board_a_cfg::BNO085_I2C_ADDR);
  }

  const uint32_t now_us = micros();
  g_last_ctrl_us = now_us;
  g_last_state_us = now_us;
  g_last_hb_us = now_us;
}

void loop() {
  poll_pi_uart();
  poll_bno085();

  const uint32_t now_us = micros();
  const uint32_t now_ms = millis();

  // 100 Hz closed-loop velocity control + watchdog
  constexpr uint32_t kCtrlPeriodUs = 1000000u / board_a_cfg::CONTROL_RATE_HZ;
  if ((now_us - g_last_ctrl_us) >= kCtrlPeriodUs) {
    const float dt_s = static_cast<float>(now_us - g_last_ctrl_us) * 1e-6f;
    g_last_ctrl_us = now_us;

    const int32_t dl = g_enc_left.sample_delta();
    const int32_t dr = g_enc_right.sample_delta();

    motion_ctrl::PwmDirOutput out_l{};
    motion_ctrl::PwmDirOutput out_r{};
    bool wd_edge = false;
    g_sup.step(now_ms, dt_s, dl, dr, &out_l, &out_r, &wd_edge);
    apply_motor_hardware(out_l, out_r);

    if (wd_edge) {
      send_fault(
          mcu_proto::FAULT_SEV_WARN,
          mcu_proto::FAULT_CODE_WATCHDOG,
          g_sup.config().watchdog_timeout_ms);
    }
  }

  // 50 Hz STATE telemetry
  constexpr uint32_t kStatePeriodUs = 1000000u / board_a_cfg::STATE_RATE_HZ;
  if ((now_us - g_last_state_us) >= kStatePeriodUs) {
    g_last_state_us = now_us;
    const uint16_t bat_mv = read_battery_mv();
    if (board_a_cfg::BATTERY_UNDERVOLT_MV > 0 && bat_mv > 2000 &&
        bat_mv < board_a_cfg::BATTERY_UNDERVOLT_MV) {
      g_active_fault_mask |= mcu_proto::FAULT_CODE_UNDERVOLT;
      g_sup.set_hw_fault(true);
      apply_motor_hardware({0.0f, true}, {0.0f, true});
    }

    mcu_proto::StateMsg st{};
    st.mcu_micros = now_us;
    st.enc_left = g_enc_left.total_counts();
    st.enc_right = g_enc_right.total_counts();
    st.vel_left_ticks_s = g_sup.vel_left_ticks_s();
    st.vel_right_ticks_s = g_sup.vel_right_ticks_s();
    st.gyro_x_rad_s = g_gyro_rad_s[0];
    st.gyro_y_rad_s = g_gyro_rad_s[1];
    st.gyro_z_rad_s = g_gyro_rad_s[2];
    st.accel_x_mps2 = g_accel_mps2[0];
    st.accel_y_mps2 = g_accel_mps2[1];
    st.accel_z_mps2 = g_accel_mps2[2];
    st.flags = g_sup.build_state_flags(g_imu_ok);
    st.battery_mv = bat_mv;

    uint8_t p[mcu_proto::LEN_STATE];
    st.pack(p);
    send_packet(mcu_proto::MSG_STATE, p, mcu_proto::LEN_STATE);
  }

  // 10 Hz autonomous HEARTBEAT fallback
  constexpr uint32_t kHbPeriodUs = 1000000u / board_a_cfg::HEARTBEAT_RATE_HZ;
  if ((now_us - g_last_hb_us) >= kHbPeriodUs) {
    send_heartbeat(now_us);
  }

  // Periodic active fault reminder (2 Hz)
  if (g_active_fault_mask != 0 && (now_ms - g_last_fault_tx_ms) >= 500u) {
    g_last_fault_tx_ms = now_ms;
    send_fault(mcu_proto::FAULT_SEV_ERROR, g_active_fault_mask, 0);
  }
}
