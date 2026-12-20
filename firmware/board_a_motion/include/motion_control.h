#ifndef MINESETU_MOTION_CONTROL_H_
#define MINESETU_MOTION_CONTROL_H_

// Pure C++ motion controller for Board A (compiles on ESP32-S3 and on host [env:native] unit tests):
//   - 100 Hz low-pass velocity estimator from encoder count deltas
//   - Slew-rate acceleration ramp
//   - PI + velocity feedforward with integrator clamping (anti-windup)
//   - Deadband compensation + Cytron MDDS5 sign-magnitude output (dir + pwm duty [0..1])
//   - 250 ms command/heartbeat watchdog + arm/disarm/e-stop latch

#include <math.h>
#include <stdint.h>

#include "board_config.h"
#include "mcu_protocol.h"

namespace motion_ctrl {

struct PwmDirOutput {
  float duty = 0.0f;     // [0.0 .. 1.0]
  bool forward = true;   // true = forward DIR level, false = reverse DIR level
};

inline float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

class WheelController {
 public:
  void reset() {
    ramped_target_ticks_s_ = 0.0f;
    filtered_vel_ticks_s_ = 0.0f;
    integral_ = 0.0f;
    initialized_ = false;
  }

  void reset_actuation() {
    ramped_target_ticks_s_ = 0.0f;
    integral_ = 0.0f;
  }

  float update_velocity_estimate(int32_t delta_ticks, float dt_s, float lpf_alpha) {
    if (dt_s <= 1e-6f) return filtered_vel_ticks_s_;
    const float raw_tps = static_cast<float>(delta_ticks) / dt_s;
    const float a = clampf(lpf_alpha, 0.01f, 1.0f);
    if (!initialized_) {
      filtered_vel_ticks_s_ = raw_tps;
      initialized_ = true;
    } else {
      filtered_vel_ticks_s_ = (1.0f - a) * filtered_vel_ticks_s_ + a * raw_tps;
    }
    return filtered_vel_ticks_s_;
  }

  PwmDirOutput compute_output(
      float target_ticks_s,
      float dt_s,
      const mcu_proto::ConfigMsg& cfg,
      float full_scale_ticks_s,
      bool enabled) {
    if (!enabled || dt_s <= 1e-6f) {
      reset_actuation();
      return PwmDirOutput{0.0f, true};
    }

    // Acceleration ramp
    const float max_step = fmaxf(10.0f, cfg.max_accel_ticks_s2) * dt_s;
    const float diff = target_ticks_s - ramped_target_ticks_s_;
    if (fabsf(diff) <= max_step) {
      ramped_target_ticks_s_ = target_ticks_s;
    } else {
      ramped_target_ticks_s_ += (diff > 0.0f) ? max_step : -max_step;
    }

    // Zero command -> release output and bleed integral cleanly
    if (fabsf(ramped_target_ticks_s_) < 1.0f && fabsf(target_ticks_s) < 1.0f) {
      integral_ = 0.0f;
      return PwmDirOutput{0.0f, true};
    }

    const float inv_fs = 1.0f / fmaxf(full_scale_ticks_s, 1.0f);
    const float norm_target = ramped_target_ticks_s_ * inv_fs;
    const float norm_meas = filtered_vel_ticks_s_ * inv_fs;
    const float err = norm_target - norm_meas;

    float u = cfg.kf * norm_target;
    if (cfg.enable_closed_loop) {
      integral_ = clampf(integral_ + cfg.ki * err * dt_s, -0.60f, 0.60f);
      u += cfg.kp * err + integral_;
    }

    // Deadband compensation outside near-zero threshold
    const float db = clampf(cfg.deadband_pwm, 0.0f, 0.30f);
    if (fabsf(u) > 1e-4f && db > 0.0f) {
      const float sign = (u > 0.0f) ? 1.0f : -1.0f;
      u = sign * (db + (1.0f - db) * clampf(fabsf(u), 0.0f, 1.0f));
    }

    u = clampf(u, -1.0f, 1.0f);
    return PwmDirOutput{fabsf(u), u >= 0.0f};
  }

  float velocity_ticks_s() const { return filtered_vel_ticks_s_; }
  float ramped_target_ticks_s() const { return ramped_target_ticks_s_; }

 private:
  float ramped_target_ticks_s_ = 0.0f;
  float filtered_vel_ticks_s_ = 0.0f;
  float integral_ = 0.0f;
  bool initialized_ = false;
};

class MotionSupervisor {
 public:
  MotionSupervisor() {
    cfg_.kp = board_a_cfg::DEFAULT_KP;
    cfg_.ki = board_a_cfg::DEFAULT_KI;
    cfg_.kf = board_a_cfg::DEFAULT_KF;
    cfg_.max_accel_ticks_s2 = board_a_cfg::DEFAULT_MAX_ACCEL_TICKS_S2;
    cfg_.deadband_pwm = board_a_cfg::DEFAULT_DEADBAND_PWM;
    cfg_.watchdog_timeout_ms = board_a_cfg::DEFAULT_WATCHDOG_MS;
    cfg_.enable_closed_loop = board_a_cfg::DEFAULT_CLOSED_LOOP;
  }

  void apply_config(const mcu_proto::ConfigMsg& c) {
    cfg_ = c;
    if (cfg_.watchdog_timeout_ms < 50) {
      cfg_.watchdog_timeout_ms = 50;
    }
  }

  void on_heartbeat(uint32_t now_ms) {
    last_pi_keepalive_ms_ = now_ms;
    has_keepalive_ = true;
  }

  void on_cmd(const mcu_proto::CmdMsg& cmd, uint32_t now_ms) {
    last_pi_keepalive_ms_ = now_ms;
    has_keepalive_ = true;
    watchdog_tripped_ = false;
    if (armed_ && !estop_latched_ && !hw_fault_active_) {
      target_left_ = cmd.left_ticks_s;
      target_right_ = cmd.right_ticks_s;
    } else {
      target_left_ = 0.0f;
      target_right_ = 0.0f;
    }
  }

  void on_arm_estop(const mcu_proto::ArmEstopMsg& msg, uint32_t now_ms) {
    last_pi_keepalive_ms_ = now_ms;
    has_keepalive_ = true;
    if (msg.action == mcu_proto::ACTION_ESTOP) {
      estop_latched_ = true;
      armed_ = false;
      zero_targets();
    } else if (msg.action == mcu_proto::ACTION_DISARM) {
      armed_ = false;
      zero_targets();
    } else if (msg.action == mcu_proto::ACTION_ARM) {
      if (msg.clear_latched) {
        estop_latched_ = false;
        watchdog_tripped_ = false;
      }
      if (!estop_latched_ && !hw_fault_active_) {
        armed_ = true;
        zero_targets();
      }
    }
  }

  void set_hw_fault(bool active) {
    hw_fault_active_ = active;
    if (active) {
      armed_ = false;
      zero_targets();
    }
  }

  // Step 100 Hz control loop; sets watchdog_just_tripped=true on a rising watchdog timeout edge.
  void step(
      uint32_t now_ms,
      float dt_s,
      int32_t delta_enc_l,
      int32_t delta_enc_r,
      PwmDirOutput* out_left,
      PwmDirOutput* out_right,
      bool* watchdog_just_tripped) {
    if (watchdog_just_tripped != nullptr) *watchdog_just_tripped = false;

    left_.update_velocity_estimate(delta_enc_l, dt_s, board_a_cfg::VEL_LPF_ALPHA);
    right_.update_velocity_estimate(delta_enc_r, dt_s, board_a_cfg::VEL_LPF_ALPHA);

    const uint32_t elapsed_ms = has_keepalive_ ? (now_ms - last_pi_keepalive_ms_) : 0xFFFFFFFFu;
    if (!has_keepalive_ || elapsed_ms > cfg_.watchdog_timeout_ms) {
      if (armed_ && !watchdog_tripped_) {
        watchdog_tripped_ = true;
        if (watchdog_just_tripped != nullptr) *watchdog_just_tripped = true;
      }
      target_left_ = 0.0f;
      target_right_ = 0.0f;
    }

    const bool drive_enabled = armed_ && !estop_latched_ && !hw_fault_active_ && !watchdog_tripped_;
    *out_left = left_.compute_output(
        target_left_, dt_s, cfg_, board_a_cfg::FULL_SCALE_TICKS_PER_S, drive_enabled);
    *out_right = right_.compute_output(
        target_right_, dt_s, cfg_, board_a_cfg::FULL_SCALE_TICKS_PER_S, drive_enabled);
  }

  uint16_t build_state_flags(bool imu_ok) const {
    uint16_t f = 0;
    if (armed_) f |= mcu_proto::STATE_FLAG_ARMED;
    if (estop_latched_) f |= mcu_proto::STATE_FLAG_ESTOP_LATCHED;
    if (watchdog_tripped_) f |= mcu_proto::STATE_FLAG_WATCHDOG_TIMEOUT;
    if (imu_ok) f |= mcu_proto::STATE_FLAG_IMU_OK;
    if (hw_fault_active_) f |= mcu_proto::STATE_FLAG_FAULT_ACTIVE;
    if (fabsf(left_.velocity_ticks_s()) > 2.0f || fabsf(right_.velocity_ticks_s()) > 2.0f) {
      f |= mcu_proto::STATE_FLAG_MOVING;
    }
    return f;
  }

  bool armed() const { return armed_; }
  bool estop_latched() const { return estop_latched_; }
  bool watchdog_tripped() const { return watchdog_tripped_; }
  float vel_left_ticks_s() const { return left_.velocity_ticks_s(); }
  float vel_right_ticks_s() const { return right_.velocity_ticks_s(); }
  const mcu_proto::ConfigMsg& config() const { return cfg_; }

 private:
  void zero_targets() {
    target_left_ = 0.0f;
    target_right_ = 0.0f;
    left_.reset_actuation();
    right_.reset_actuation();
  }

  mcu_proto::ConfigMsg cfg_{};
  WheelController left_{};
  WheelController right_{};
  float target_left_ = 0.0f;
  float target_right_ = 0.0f;
  uint32_t last_pi_keepalive_ms_ = 0;
  bool has_keepalive_ = false;
  bool armed_ = false;
  bool estop_latched_ = false;
  bool watchdog_tripped_ = false;
  bool hw_fault_active_ = false;
};

}  // namespace motion_ctrl

#endif  // MINESETU_MOTION_CONTROL_H_
