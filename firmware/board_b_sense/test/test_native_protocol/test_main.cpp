#include <unity.h>

#include "sense_helpers.h"
#include "test_golden_vectors_common.h"

void setUp() {}
void tearDown() {}

void test_protocol_golden_vectors() {
  proto_golden_test::run_all_protocol_golden_tests();
}

void test_adc_oversampling_and_sensor_error_flags() {
  const uint16_t raw[16] = {
      800, 804, 798, 802, 801, 799, 803, 797,
      800, 802, 798, 800, 801, 799, 800, 800,
  };
  const uint16_t mv[16] = {
      645, 648, 643, 646, 645, 644, 647, 642,
      645, 646, 644, 645, 645, 645, 645, 645,
  };
  const auto ok_avg = sense_helpers::average_adc_samples(raw, mv, 16);
  TEST_ASSERT_EQUAL_UINT16(800, ok_avg.mean_raw);
  TEST_ASSERT_EQUAL_UINT16(645, ok_avg.mean_mv);
  TEST_ASSERT_FALSE(ok_avg.rail_fault);

  // Rail short (< 10 mV) triggers fault flag
  const uint16_t short_mv[4] = {2, 3, 2, 1};
  const uint16_t short_raw[4] = {3, 4, 3, 2};
  const auto short_avg = sense_helpers::average_adc_samples(short_raw, short_mv, 4);
  TEST_ASSERT_TRUE(short_avg.rail_fault);

  // Temperature scaling and offline sentinel
  TEST_ASSERT_EQUAL_INT16(2375, sense_helpers::encode_temp_centi_c(23.75f, true));
  TEST_ASSERT_EQUAL_INT16(-525, sense_helpers::encode_temp_centi_c(-5.25f, true));
  TEST_ASSERT_EQUAL_INT16(mcu_proto::TEMP_INVALID_CENTI_C, sense_helpers::encode_temp_centi_c(25.0f, false));

  // Per-channel error bit mapping
  TEST_ASSERT_EQUAL_HEX16(mcu_proto::SENS_ERR_ADC_MQ4, sense_helpers::adc_error_bit(0));
  TEST_ASSERT_EQUAL_HEX16(mcu_proto::SENS_ERR_ADC_AO03, sense_helpers::adc_error_bit(3));
  TEST_ASSERT_EQUAL_HEX16(mcu_proto::SENS_ERR_TOF_CLIFF_L, sense_helpers::tof_error_bit(0));
  TEST_ASSERT_EQUAL_HEX16(mcu_proto::SENS_ERR_TOF_FWD_R, sense_helpers::tof_error_bit(3));
}

int main(int argc, char** argv) {
  (void)argc;
  (void)argv;
  UNITY_BEGIN();
  RUN_TEST(test_protocol_golden_vectors);
  RUN_TEST(test_adc_oversampling_and_sensor_error_flags);
  return UNITY_END();
}
