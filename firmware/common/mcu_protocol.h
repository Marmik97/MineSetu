#ifndef MINESETU_MCU_PROTOCOL_H_
#define MINESETU_MCU_PROTOCOL_H_

// Shared binary UART protocol v1 header for ESP32-S3 firmware and native host unit tests.
// Frame layout (little-endian multi-byte integers and IEEE-754 floats):
//   [0xAA, 0x55, len, type, seq, payload[0..len-1], crc_lo, crc_hi]
// CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, xorout=0x0000) over [len, type, seq, payload...].

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace mcu_proto {

static constexpr uint8_t PROTO_VERSION = 1;
static constexpr uint8_t SYNC0 = 0xAA;
static constexpr uint8_t SYNC1 = 0x55;
static constexpr uint8_t MAX_PAYLOAD_LEN = 64;
static constexpr size_t HEADER_LEN = 5;
static constexpr size_t CRC_LEN = 2;
static constexpr size_t MAX_FRAME_LEN = HEADER_LEN + MAX_PAYLOAD_LEN + CRC_LEN;

// Node IDs
static constexpr uint8_t NODE_PI = 0x00;
static constexpr uint8_t NODE_BOARD_A_MOTION = 0x01;
static constexpr uint8_t NODE_BOARD_B_SENSE = 0x02;

// Message types
static constexpr uint8_t MSG_HEARTBEAT = 0x01;
static constexpr uint8_t MSG_CMD = 0x10;
static constexpr uint8_t MSG_STATE = 0x11;
static constexpr uint8_t MSG_SENSORS = 0x20;
static constexpr uint8_t MSG_CONFIG = 0x30;
static constexpr uint8_t MSG_ARM_ESTOP = 0x40;
static constexpr uint8_t MSG_FAULT = 0x50;

// ARM / ESTOP actions
static constexpr uint8_t ACTION_DISARM = 0x00;
static constexpr uint8_t ACTION_ARM = 0x01;
static constexpr uint8_t ACTION_ESTOP = 0xFF;

// STATE flags
static constexpr uint16_t STATE_FLAG_ARMED = (1u << 0);
static constexpr uint16_t STATE_FLAG_ESTOP_LATCHED = (1u << 1);
static constexpr uint16_t STATE_FLAG_WATCHDOG_TIMEOUT = (1u << 2);
static constexpr uint16_t STATE_FLAG_IMU_OK = (1u << 3);
static constexpr uint16_t STATE_FLAG_FAULT_ACTIVE = (1u << 4);
static constexpr uint16_t STATE_FLAG_MOVING = (1u << 5);

// SENSORS error flags
static constexpr uint16_t SENS_ERR_ADC_MQ4 = (1u << 0);
static constexpr uint16_t SENS_ERR_ADC_MQ7 = (1u << 1);
static constexpr uint16_t SENS_ERR_ADC_MQ136 = (1u << 2);
static constexpr uint16_t SENS_ERR_ADC_AO03 = (1u << 3);
static constexpr uint16_t SENS_ERR_MCP9808 = (1u << 4);
static constexpr uint16_t SENS_ERR_TOF_CLIFF_L = (1u << 5);
static constexpr uint16_t SENS_ERR_TOF_CLIFF_R = (1u << 6);
static constexpr uint16_t SENS_ERR_TOF_FWD_L = (1u << 7);
static constexpr uint16_t SENS_ERR_TOF_FWD_R = (1u << 8);
static constexpr uint16_t SENS_ERR_I2C_BUS = (1u << 9);

// VL53L1X range status codes
static constexpr uint8_t TOF_STATUS_VALID = 0;
static constexpr uint8_t TOF_STATUS_TIMEOUT = 0xFE;
static constexpr uint8_t TOF_STATUS_I2C_ERROR = 0xFF;
static constexpr int16_t TEMP_INVALID_CENTI_C = -32768;
static constexpr uint16_t TOF_INVALID_MM = 0xFFFF;

// FAULT severity & codes
static constexpr uint8_t FAULT_SEV_WARN = 1;
static constexpr uint8_t FAULT_SEV_ERROR = 2;
static constexpr uint8_t FAULT_SEV_CRITICAL = 3;

static constexpr uint16_t FAULT_CODE_NONE = 0x0000;
static constexpr uint16_t FAULT_CODE_WATCHDOG = 0x0001;
static constexpr uint16_t FAULT_CODE_ESTOP = 0x0002;
static constexpr uint16_t FAULT_CODE_IMU_FAIL = 0x0004;
static constexpr uint16_t FAULT_CODE_ENCODER_FAIL = 0x0008;
static constexpr uint16_t FAULT_CODE_UNDERVOLT = 0x0010;
static constexpr uint16_t FAULT_CODE_I2C_SENSOR = 0x0020;
static constexpr uint16_t FAULT_CODE_CRC_BURST = 0x0040;

// Payload byte sizes
static constexpr uint8_t LEN_HEARTBEAT = 10;
static constexpr uint8_t LEN_CMD = 8;
static constexpr uint8_t LEN_STATE = 48;
static constexpr uint8_t LEN_SENSORS = 36;
static constexpr uint8_t LEN_CONFIG = 24;
static constexpr uint8_t LEN_ARM_ESTOP = 2;
static constexpr uint8_t LEN_FAULT = 10;

inline int expected_payload_len(uint8_t msg_type) {
  switch (msg_type) {
    case MSG_HEARTBEAT: return LEN_HEARTBEAT;
    case MSG_CMD: return LEN_CMD;
    case MSG_STATE: return LEN_STATE;
    case MSG_SENSORS: return LEN_SENSORS;
    case MSG_CONFIG: return LEN_CONFIG;
    case MSG_ARM_ESTOP: return LEN_ARM_ESTOP;
    case MSG_FAULT: return LEN_FAULT;
    default: return -1;
  }
}

inline uint16_t crc16_ccitt_false(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 0x8000u) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

// Endian-safe little-endian serialization helpers
inline void put_u16_le(uint8_t* dst, uint16_t v) {
  dst[0] = static_cast<uint8_t>(v & 0xFFu);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void put_i16_le(uint8_t* dst, int16_t v) {
  put_u16_le(dst, static_cast<uint16_t>(v));
}

inline void put_u32_le(uint8_t* dst, uint32_t v) {
  dst[0] = static_cast<uint8_t>(v & 0xFFu);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
  dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline void put_i32_le(uint8_t* dst, int32_t v) {
  put_u32_le(dst, static_cast<uint32_t>(v));
}

inline void put_f32_le(uint8_t* dst, float v) {
  uint32_t bits = 0;
  static_assert(sizeof(float) == sizeof(uint32_t), "float must be 32-bit IEEE-754");
  memcpy(&bits, &v, sizeof(uint32_t));
  put_u32_le(dst, bits);
}

inline uint16_t get_u16_le(const uint8_t* src) {
  return static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8);
}

inline int16_t get_i16_le(const uint8_t* src) {
  return static_cast<int16_t>(get_u16_le(src));
}

inline uint32_t get_u32_le(const uint8_t* src) {
  return static_cast<uint32_t>(src[0]) |
         (static_cast<uint32_t>(src[1]) << 8) |
         (static_cast<uint32_t>(src[2]) << 16) |
         (static_cast<uint32_t>(src[3]) << 24);
}

inline int32_t get_i32_le(const uint8_t* src) {
  return static_cast<int32_t>(get_u32_le(src));
}

inline float get_f32_le(const uint8_t* src) {
  uint32_t bits = get_u32_le(src);
  float out = 0.0f;
  memcpy(&out, &bits, sizeof(float));
  return out;
}

inline size_t encode_frame(
    uint8_t msg_type,
    uint8_t seq,
    const uint8_t* payload,
    uint8_t payload_len,
    uint8_t* out_buf,
    size_t out_capacity) {
  if (payload_len > MAX_PAYLOAD_LEN) {
    return 0;
  }
  const size_t total = HEADER_LEN + payload_len + CRC_LEN;
  if (out_capacity < total) {
    return 0;
  }
  out_buf[0] = SYNC0;
  out_buf[1] = SYNC1;
  out_buf[2] = payload_len;
  out_buf[3] = msg_type;
  out_buf[4] = seq;
  if (payload_len > 0 && payload != nullptr) {
    memcpy(&out_buf[HEADER_LEN], payload, payload_len);
  }
  const uint16_t crc = crc16_ccitt_false(&out_buf[2], 3u + payload_len);
  put_u16_le(&out_buf[HEADER_LEN + payload_len], crc);
  return total;
}

struct DecodedFrame {
  uint8_t msg_type;
  uint8_t seq;
  uint8_t len;
  uint8_t payload[MAX_PAYLOAD_LEN];
};

class FrameParser {
 public:
  FrameParser() { reset(); }

  void reset() {
    buf_len_ = 0;
  }

  // Feed one byte at a time. Returns true when out_frame is populated with a valid CRC-checked frame.
  bool feed_byte(uint8_t byte, DecodedFrame* out_frame) {
    if (buf_len_ >= sizeof(buf_)) {
      drop_front(1);
    }
    buf_[buf_len_++] = byte;

    while (buf_len_ >= 2) {
      if (buf_[0] != SYNC0) {
        drop_front(1);
        ++resync_bytes;
        continue;
      }
      if (buf_[1] != SYNC1) {
        drop_front(1);
        ++resync_bytes;
        continue;
      }
      if (buf_len_ < HEADER_LEN) {
        return false;
      }
      const uint8_t plen = buf_[2];
      const uint8_t mtype = buf_[3];
      const int exp_len = expected_payload_len(mtype);
      if (plen > MAX_PAYLOAD_LEN || (exp_len >= 0 && static_cast<int>(plen) != exp_len)) {
        ++length_errors;
        drop_front(1);
        continue;
      }
      const size_t total = HEADER_LEN + plen + CRC_LEN;
      if (buf_len_ < total) {
        return false;
      }
      const uint16_t rx_crc = get_u16_le(&buf_[HEADER_LEN + plen]);
      const uint16_t calc_crc = crc16_ccitt_false(&buf_[2], 3u + plen);
      if (rx_crc != calc_crc) {
        ++crc_errors;
        drop_front(1);
        continue;
      }
      if (out_frame != nullptr) {
        out_frame->msg_type = mtype;
        out_frame->seq = buf_[4];
        out_frame->len = plen;
        if (plen > 0) {
          memcpy(out_frame->payload, &buf_[HEADER_LEN], plen);
        }
      }
      drop_front(total);
      ++frames_ok;
      return true;
    }
    return false;
  }

  uint32_t frames_ok = 0;
  uint32_t crc_errors = 0;
  uint32_t length_errors = 0;
  uint32_t resync_bytes = 0;

 private:
  void drop_front(size_t n) {
    if (n >= buf_len_) {
      buf_len_ = 0;
      return;
    }
    memmove(&buf_[0], &buf_[n], buf_len_ - n);
    buf_len_ -= n;
  }

  uint8_t buf_[MAX_FRAME_LEN * 2];
  size_t buf_len_ = 0;
};

// Typed message structs and pack/unpack functions

struct HeartbeatMsg {
  uint8_t version = PROTO_VERSION;
  uint8_t node_id = NODE_PI;
  uint32_t sender_micros = 0;
  uint32_t echo_micros = 0;

  void pack(uint8_t out[LEN_HEARTBEAT]) const {
    out[0] = version;
    out[1] = node_id;
    put_u32_le(&out[2], sender_micros);
    put_u32_le(&out[6], echo_micros);
  }

  static bool unpack(const uint8_t* data, size_t len, HeartbeatMsg* out) {
    if (len != LEN_HEARTBEAT || out == nullptr) return false;
    out->version = data[0];
    out->node_id = data[1];
    out->sender_micros = get_u32_le(&data[2]);
    out->echo_micros = get_u32_le(&data[6]);
    return true;
  }
};

struct CmdMsg {
  float left_ticks_s = 0.0f;
  float right_ticks_s = 0.0f;

  void pack(uint8_t out[LEN_CMD]) const {
    put_f32_le(&out[0], left_ticks_s);
    put_f32_le(&out[4], right_ticks_s);
  }

  static bool unpack(const uint8_t* data, size_t len, CmdMsg* out) {
    if (len != LEN_CMD || out == nullptr) return false;
    out->left_ticks_s = get_f32_le(&data[0]);
    out->right_ticks_s = get_f32_le(&data[4]);
    return true;
  }
};

struct StateMsg {
  uint32_t mcu_micros = 0;
  int32_t enc_left = 0;
  int32_t enc_right = 0;
  float vel_left_ticks_s = 0.0f;
  float vel_right_ticks_s = 0.0f;
  float gyro_x_rad_s = 0.0f;
  float gyro_y_rad_s = 0.0f;
  float gyro_z_rad_s = 0.0f;
  float accel_x_mps2 = 0.0f;
  float accel_y_mps2 = 0.0f;
  float accel_z_mps2 = 0.0f;
  uint16_t flags = 0;
  uint16_t battery_mv = 0;

  void pack(uint8_t out[LEN_STATE]) const {
    put_u32_le(&out[0], mcu_micros);
    put_i32_le(&out[4], enc_left);
    put_i32_le(&out[8], enc_right);
    put_f32_le(&out[12], vel_left_ticks_s);
    put_f32_le(&out[16], vel_right_ticks_s);
    put_f32_le(&out[20], gyro_x_rad_s);
    put_f32_le(&out[24], gyro_y_rad_s);
    put_f32_le(&out[28], gyro_z_rad_s);
    put_f32_le(&out[32], accel_x_mps2);
    put_f32_le(&out[36], accel_y_mps2);
    put_f32_le(&out[40], accel_z_mps2);
    put_u16_le(&out[44], flags);
    put_u16_le(&out[46], battery_mv);
  }

  static bool unpack(const uint8_t* data, size_t len, StateMsg* out) {
    if (len != LEN_STATE || out == nullptr) return false;
    out->mcu_micros = get_u32_le(&data[0]);
    out->enc_left = get_i32_le(&data[4]);
    out->enc_right = get_i32_le(&data[8]);
    out->vel_left_ticks_s = get_f32_le(&data[12]);
    out->vel_right_ticks_s = get_f32_le(&data[16]);
    out->gyro_x_rad_s = get_f32_le(&data[20]);
    out->gyro_y_rad_s = get_f32_le(&data[24]);
    out->gyro_z_rad_s = get_f32_le(&data[28]);
    out->accel_x_mps2 = get_f32_le(&data[32]);
    out->accel_y_mps2 = get_f32_le(&data[36]);
    out->accel_z_mps2 = get_f32_le(&data[40]);
    out->flags = get_u16_le(&data[44]);
    out->battery_mv = get_u16_le(&data[46]);
    return true;
  }
};

struct SensorsMsg {
  uint32_t mcu_micros = 0;
  uint16_t adc_raw[4] = {0, 0, 0, 0};
  uint16_t adc_mv[4] = {0, 0, 0, 0};
  int16_t temp_centi_c = TEMP_INVALID_CENTI_C;
  uint16_t tof_range_mm[4] = {TOF_INVALID_MM, TOF_INVALID_MM, TOF_INVALID_MM, TOF_INVALID_MM};
  uint8_t tof_status[4] = {TOF_STATUS_I2C_ERROR, TOF_STATUS_I2C_ERROR, TOF_STATUS_I2C_ERROR, TOF_STATUS_I2C_ERROR};
  uint16_t sensor_flags = 0;

  void pack(uint8_t out[LEN_SENSORS]) const {
    put_u32_le(&out[0], mcu_micros);
    for (size_t i = 0; i < 4; ++i) put_u16_le(&out[4 + i * 2], adc_raw[i]);
    for (size_t i = 0; i < 4; ++i) put_u16_le(&out[12 + i * 2], adc_mv[i]);
    put_i16_le(&out[20], temp_centi_c);
    for (size_t i = 0; i < 4; ++i) put_u16_le(&out[22 + i * 2], tof_range_mm[i]);
    for (size_t i = 0; i < 4; ++i) out[30 + i] = tof_status[i];
    put_u16_le(&out[34], sensor_flags);
  }

  static bool unpack(const uint8_t* data, size_t len, SensorsMsg* out) {
    if (len != LEN_SENSORS || out == nullptr) return false;
    out->mcu_micros = get_u32_le(&data[0]);
    for (size_t i = 0; i < 4; ++i) out->adc_raw[i] = get_u16_le(&data[4 + i * 2]);
    for (size_t i = 0; i < 4; ++i) out->adc_mv[i] = get_u16_le(&data[12 + i * 2]);
    out->temp_centi_c = get_i16_le(&data[20]);
    for (size_t i = 0; i < 4; ++i) out->tof_range_mm[i] = get_u16_le(&data[22 + i * 2]);
    for (size_t i = 0; i < 4; ++i) out->tof_status[i] = data[30 + i];
    out->sensor_flags = get_u16_le(&data[34]);
    return true;
  }
};

struct ConfigMsg {
  float kp = 0.45f;
  float ki = 1.20f;
  float kf = 0.80f;
  float max_accel_ticks_s2 = 4500.0f;
  float deadband_pwm = 0.06f;
  uint16_t watchdog_timeout_ms = 250;
  uint8_t enable_closed_loop = 1;
  uint8_t reserved = 0;

  void pack(uint8_t out[LEN_CONFIG]) const {
    put_f32_le(&out[0], kp);
    put_f32_le(&out[4], ki);
    put_f32_le(&out[8], kf);
    put_f32_le(&out[12], max_accel_ticks_s2);
    put_f32_le(&out[16], deadband_pwm);
    put_u16_le(&out[20], watchdog_timeout_ms);
    out[22] = enable_closed_loop ? 1u : 0u;
    out[23] = reserved;
  }

  static bool unpack(const uint8_t* data, size_t len, ConfigMsg* out) {
    if (len != LEN_CONFIG || out == nullptr) return false;
    out->kp = get_f32_le(&data[0]);
    out->ki = get_f32_le(&data[4]);
    out->kf = get_f32_le(&data[8]);
    out->max_accel_ticks_s2 = get_f32_le(&data[12]);
    out->deadband_pwm = get_f32_le(&data[16]);
    out->watchdog_timeout_ms = get_u16_le(&data[20]);
    out->enable_closed_loop = data[22] ? 1u : 0u;
    out->reserved = data[23];
    return true;
  }
};

struct ArmEstopMsg {
  uint8_t action = ACTION_DISARM;
  uint8_t clear_latched = 0;

  void pack(uint8_t out[LEN_ARM_ESTOP]) const {
    out[0] = action;
    out[1] = clear_latched ? 1u : 0u;
  }

  static bool unpack(const uint8_t* data, size_t len, ArmEstopMsg* out) {
    if (len != LEN_ARM_ESTOP || out == nullptr) return false;
    out->action = data[0];
    out->clear_latched = data[1] ? 1u : 0u;
    return true;
  }
};

struct FaultMsg {
  uint8_t node_id = NODE_BOARD_A_MOTION;
  uint8_t severity = FAULT_SEV_WARN;
  uint16_t fault_code = FAULT_CODE_NONE;
  uint16_t detail = 0;
  uint32_t mcu_micros = 0;

  void pack(uint8_t out[LEN_FAULT]) const {
    out[0] = node_id;
    out[1] = severity;
    put_u16_le(&out[2], fault_code);
    put_u16_le(&out[4], detail);
    put_u32_le(&out[6], mcu_micros);
  }

  static bool unpack(const uint8_t* data, size_t len, FaultMsg* out) {
    if (len != LEN_FAULT || out == nullptr) return false;
    out->node_id = data[0];
    out->severity = data[1];
    out->fault_code = get_u16_le(&data[2]);
    out->detail = get_u16_le(&data[4]);
    out->mcu_micros = get_u32_le(&data[6]);
    return true;
  }
};

}  // namespace mcu_proto

#endif  // MINESETU_MCU_PROTOCOL_H_
