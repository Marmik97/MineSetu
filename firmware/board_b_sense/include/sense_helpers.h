#ifndef MINESETU_SENSE_HELPERS_H_
#define MINESETU_SENSE_HELPERS_H_

// Pure C++ averaging, scaling, and per-sensor error-flag helpers for Board B (shared with native tests).

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "board_config.h"
#include "mcu_protocol.h"

namespace sense_helpers {

struct OversampledAdcResult {
  uint16_t mean_raw = 0;
  uint16_t mean_mv = 0;
  bool rail_fault = false;
};

inline OversampledAdcResult average_adc_samples(
    const uint16_t* raw_samples,
    const uint16_t* mv_samples,
    size_t count,
    uint16_t low_fault_mv = board_b_cfg::ADC_FAULT_LOW_MV,
    uint16_t high_fault_mv = board_b_cfg::ADC_FAULT_HIGH_MV) {
  OversampledAdcResult res{};
  if (count == 0 || raw_samples == nullptr || mv_samples == nullptr) {
    res.rail_fault = true;
    return res;
  }
  uint32_t sum_raw = 0;
  uint32_t sum_mv = 0;
  for (size_t i = 0; i < count; ++i) {
    sum_raw += raw_samples[i];
    sum_mv += mv_samples[i];
  }
  res.mean_raw = static_cast<uint16_t>((sum_raw + (count / 2)) / count);
  res.mean_mv = static_cast<uint16_t>((sum_mv + (count / 2)) / count);
  res.rail_fault = (res.mean_mv < low_fault_mv) || (res.mean_mv > high_fault_mv);
  return res;
}

inline int16_t encode_temp_centi_c(float temp_c, bool sensor_ok) {
  if (!sensor_ok || !isfinite(temp_c) || temp_c < -55.0f || temp_c > 150.0f) {
    return mcu_proto::TEMP_INVALID_CENTI_C;
  }
  const long scaled = lroundf(temp_c * 100.0f);
  if (scaled < -32767L) return -32767;
  if (scaled > 32767L) return 32767;
  return static_cast<int16_t>(scaled);
}

inline uint16_t adc_error_bit(size_t ch_idx) {
  static constexpr uint16_t kBits[4] = {
      mcu_proto::SENS_ERR_ADC_MQ4,
      mcu_proto::SENS_ERR_ADC_MQ7,
      mcu_proto::SENS_ERR_ADC_MQ136,
      mcu_proto::SENS_ERR_ADC_AO03,
  };
  return (ch_idx < 4) ? kBits[ch_idx] : 0u;
}

inline uint16_t tof_error_bit(size_t tof_idx) {
  static constexpr uint16_t kBits[4] = {
      mcu_proto::SENS_ERR_TOF_CLIFF_L,
      mcu_proto::SENS_ERR_TOF_CLIFF_R,
      mcu_proto::SENS_ERR_TOF_FWD_L,
      mcu_proto::SENS_ERR_TOF_FWD_R,
  };
  return (tof_idx < 4) ? kBits[tof_idx] : 0u;
}

}  // namespace sense_helpers

#endif  // MINESETU_SENSE_HELPERS_H_
