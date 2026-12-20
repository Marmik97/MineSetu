#ifndef MINESETU_TEST_GOLDEN_VECTORS_COMMON_H_
#define MINESETU_TEST_GOLDEN_VECTORS_COMMON_H_

// Native (host) golden-vector test suite reading ../common/protocol_golden_vectors.json directly,
// ensuring C++ firmware and Python driver implementations never drift.

#include <fstream>
#include <math.h>
#include <sstream>
#include <string>
#include <unity.h>
#include <vector>

#include "mcu_protocol.h"

namespace proto_golden_test {

inline int hex_nibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  return -1;
}

inline std::vector<uint8_t> hex_to_bytes(const std::string& hex) {
  std::vector<uint8_t> out;
  out.reserve(hex.size() / 2);
  for (size_t i = 0; i + 1 < hex.size(); i += 2) {
    int hi = hex_nibble(hex[i]);
    int lo = hex_nibble(hex[i + 1]);
    TEST_ASSERT_TRUE_MESSAGE(hi >= 0 && lo >= 0, "Invalid hex digit in golden JSON");
    out.push_back(static_cast<uint8_t>((hi << 4) | lo));
  }
  return out;
}

inline std::string load_golden_json_text() {
  const char* candidates[] = {
      "../common/protocol_golden_vectors.json",
      "firmware/common/protocol_golden_vectors.json",
      "../../firmware/common/protocol_golden_vectors.json",
  };
  for (const char* path : candidates) {
    std::ifstream ifs(path);
    if (ifs.good()) {
      std::ostringstream oss;
      oss << ifs.rdbuf();
      return oss.str();
    }
  }
  TEST_FAIL_MESSAGE("Could not open firmware/common/protocol_golden_vectors.json");
  return "";
}

inline std::string extract_frame_hex_for_case(const std::string& json_txt, const std::string& case_name) {
  const std::string needle = "\"name\": \"" + case_name + "\"";
  size_t pos = json_txt.find(needle);
  TEST_ASSERT_NOT_EQUAL_MESSAGE(std::string::npos, pos, case_name.c_str());
  const std::string fkey = "\"frame_hex\": \"";
  size_t fpos = json_txt.find(fkey, pos);
  TEST_ASSERT_NOT_EQUAL_MESSAGE(std::string::npos, fpos, "frame_hex missing");
  fpos += fkey.size();
  size_t fend = json_txt.find('"', fpos);
  TEST_ASSERT_NOT_EQUAL_MESSAGE(std::string::npos, fend, "frame_hex closing quote missing");
  return json_txt.substr(fpos, fend - fpos);
}

inline void assert_reencoded_matches_golden(
    const std::string& json_txt,
    const std::string& case_name,
    uint8_t expected_type,
    uint8_t expected_seq,
    const uint8_t* c_payload,
    uint8_t c_payload_len,
    mcu_proto::DecodedFrame* decoded_out) {
  const std::string frame_hex = extract_frame_hex_for_case(json_txt, case_name);
  const std::vector<uint8_t> golden_wire = hex_to_bytes(frame_hex);

  uint8_t built[mcu_proto::MAX_FRAME_LEN];
  const size_t built_len = mcu_proto::encode_frame(
      expected_type, expected_seq, c_payload, c_payload_len, built, sizeof(built));
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(golden_wire.size(), built_len, case_name.c_str());
  TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(golden_wire.data(), built, built_len, case_name.c_str());

  mcu_proto::FrameParser parser;
  bool got = false;
  for (size_t i = 0; i < golden_wire.size(); ++i) {
    if (parser.feed_byte(golden_wire[i], decoded_out)) {
      got = true;
      TEST_ASSERT_EQUAL_UINT32(golden_wire.size() - 1, i);
    }
  }
  TEST_ASSERT_TRUE_MESSAGE(got, case_name.c_str());
  TEST_ASSERT_EQUAL_UINT8(expected_type, decoded_out->msg_type);
  TEST_ASSERT_EQUAL_UINT8(expected_seq, decoded_out->seq);
  TEST_ASSERT_EQUAL_UINT8(c_payload_len, decoded_out->len);
}

inline void run_all_protocol_golden_tests() {
  using namespace mcu_proto;
  const char* std_check = "123456789";
  TEST_ASSERT_EQUAL_HEX16(
      0x29B1, crc16_ccitt_false(reinterpret_cast<const uint8_t*>(std_check), 9));

  const std::string jtxt = load_golden_json_text();
  DecodedFrame df{};

  // 1. HEARTBEAT
  {
    HeartbeatMsg hb{};
    hb.version = PROTO_VERSION;
    hb.node_id = NODE_BOARD_A_MOTION;
    hb.sender_micros = 123456789u;
    hb.echo_micros = 123455500u;
    uint8_t p[LEN_HEARTBEAT];
    hb.pack(p);
    assert_reencoded_matches_golden(jtxt, "heartbeat_board_a", MSG_HEARTBEAT, 1, p, LEN_HEARTBEAT, &df);
    HeartbeatMsg u{};
    TEST_ASSERT_TRUE(HeartbeatMsg::unpack(df.payload, df.len, &u));
    TEST_ASSERT_EQUAL_UINT8(1, u.version);
    TEST_ASSERT_EQUAL_UINT8(1, u.node_id);
    TEST_ASSERT_EQUAL_UINT32(123456789u, u.sender_micros);
    TEST_ASSERT_EQUAL_UINT32(123455500u, u.echo_micros);
  }

  // 2. CMD
  {
    CmdMsg cmd{};
    cmd.left_ticks_s = 725.5f;
    cmd.right_ticks_s = -362.75f;
    uint8_t p[LEN_CMD];
    cmd.pack(p);
    assert_reencoded_matches_golden(jtxt, "cmd_turn_right", MSG_CMD, 42, p, LEN_CMD, &df);
    CmdMsg u{};
    TEST_ASSERT_TRUE(CmdMsg::unpack(df.payload, df.len, &u));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 725.5f, u.left_ticks_s);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -362.75f, u.right_ticks_s);
  }

  // 3. STATE
  {
    StateMsg st{};
    st.mcu_micros = 987654321u;
    st.enc_left = 14400;
    st.enc_right = -7200;
    st.vel_left_ticks_s = 720.0f;
    st.vel_right_ticks_s = -360.0f;
    st.gyro_x_rad_s = 0.0125f;
    st.gyro_y_rad_s = -0.005f;
    st.gyro_z_rad_s = 0.45f;
    st.accel_x_mps2 = 0.12f;
    st.accel_y_mps2 = -0.04f;
    st.accel_z_mps2 = 9.81f;
    st.flags = STATE_FLAG_ARMED | STATE_FLAG_IMU_OK | STATE_FLAG_MOVING;
    st.battery_mv = 12450u;
    uint8_t p[LEN_STATE];
    st.pack(p);
    assert_reencoded_matches_golden(jtxt, "state_armed_moving", MSG_STATE, 100, p, LEN_STATE, &df);
    StateMsg u{};
    TEST_ASSERT_TRUE(StateMsg::unpack(df.payload, df.len, &u));
    TEST_ASSERT_EQUAL_INT32(14400, u.enc_left);
    TEST_ASSERT_EQUAL_INT32(-7200, u.enc_right);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 9.81f, u.accel_z_mps2);
    TEST_ASSERT_EQUAL_UINT16(12450u, u.battery_mv);
  }

  // 4. SENSORS
  {
    SensorsMsg s{};
    s.mcu_micros = 555666777u;
    s.adc_raw[0] = 745; s.adc_raw[1] = 620; s.adc_raw[2] = 810; s.adc_raw[3] = 1480;
    s.adc_mv[0] = 600; s.adc_mv[1] = 500; s.adc_mv[2] = 652; s.adc_mv[3] = 1192;
    s.temp_centi_c = 2375;
    s.tof_range_mm[0] = 274; s.tof_range_mm[1] = 278; s.tof_range_mm[2] = 845; s.tof_range_mm[3] = 1120;
    s.tof_status[0] = 0; s.tof_status[1] = 0; s.tof_status[2] = 0; s.tof_status[3] = 0;
    s.sensor_flags = 0;
    uint8_t p[LEN_SENSORS];
    s.pack(p);
    assert_reencoded_matches_golden(jtxt, "sensors_nominal", MSG_SENSORS, 17, p, LEN_SENSORS, &df);
    SensorsMsg u{};
    TEST_ASSERT_TRUE(SensorsMsg::unpack(df.payload, df.len, &u));
    TEST_ASSERT_EQUAL_INT16(2375, u.temp_centi_c);
    TEST_ASSERT_EQUAL_UINT16(274, u.tof_range_mm[0]);
    TEST_ASSERT_EQUAL_UINT16(1120, u.tof_range_mm[3]);
  }

  // 5. CONFIG
  {
    ConfigMsg c{};
    c.kp = 0.45f;
    c.ki = 1.20f;
    c.kf = 0.80f;
    c.max_accel_ticks_s2 = 3600.0f;
    c.deadband_pwm = 0.06f;
    c.watchdog_timeout_ms = 250;
    c.enable_closed_loop = 1;
    c.reserved = 0;
    uint8_t p[LEN_CONFIG];
    c.pack(p);
    assert_reencoded_matches_golden(jtxt, "config_default_pi", MSG_CONFIG, 3, p, LEN_CONFIG, &df);
    ConfigMsg u{};
    TEST_ASSERT_TRUE(ConfigMsg::unpack(df.payload, df.len, &u));
    TEST_ASSERT_EQUAL_UINT16(250, u.watchdog_timeout_ms);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.45f, u.kp);
  }

  // 6 & 7. ARM / ESTOP
  {
    ArmEstopMsg arm{ACTION_ARM, 1};
    uint8_t p[LEN_ARM_ESTOP];
    arm.pack(p);
    assert_reencoded_matches_golden(jtxt, "arm_clear_latch", MSG_ARM_ESTOP, 8, p, LEN_ARM_ESTOP, &df);

    ArmEstopMsg es{ACTION_ESTOP, 0};
    es.pack(p);
    assert_reencoded_matches_golden(jtxt, "estop_trigger", MSG_ARM_ESTOP, 9, p, LEN_ARM_ESTOP, &df);
  }

  // 8. FAULT
  {
    FaultMsg f{};
    f.node_id = NODE_BOARD_A_MOTION;
    f.severity = FAULT_SEV_CRITICAL;
    f.fault_code = FAULT_CODE_WATCHDOG;
    f.detail = 250;
    f.mcu_micros = 987904321u;
    uint8_t p[LEN_FAULT];
    f.pack(p);
    assert_reencoded_matches_golden(jtxt, "fault_watchdog", MSG_FAULT, 255, p, LEN_FAULT, &df);
    FaultMsg u{};
    TEST_ASSERT_TRUE(FaultMsg::unpack(df.payload, df.len, &u));
    TEST_ASSERT_EQUAL_UINT16(FAULT_CODE_WATCHDOG, u.fault_code);
  }

  // 9. Negative / corrupted golden vectors + resync recovery
  {
    FrameParser parser;
    for (const char* bad_name : {"corrupted_crc_last_byte", "oversized_payload_len", "wrong_len_for_msg_cmd"}) {
      const auto bad_bytes = hex_to_bytes(extract_frame_hex_for_case(jtxt, bad_name));
      for (uint8_t b : bad_bytes) {
        TEST_ASSERT_FALSE_MESSAGE(parser.feed_byte(b, &df), bad_name);
      }
    }
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, parser.crc_errors);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(2, parser.length_errors);

    // Immediately feed a valid golden frame -> must resync and decode cleanly
    const auto good_bytes = hex_to_bytes(extract_frame_hex_for_case(jtxt, "arm_clear_latch"));
    bool recovered = false;
    for (uint8_t b : good_bytes) {
      if (parser.feed_byte(b, &df)) recovered = true;
    }
    TEST_ASSERT_TRUE(recovered);
    TEST_ASSERT_EQUAL_UINT8(MSG_ARM_ESTOP, df.msg_type);
  }
}

}  // namespace proto_golden_test

#endif  // MINESETU_TEST_GOLDEN_VECTORS_COMMON_H_
