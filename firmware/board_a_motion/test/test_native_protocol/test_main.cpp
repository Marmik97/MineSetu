#include <unity.h>

#include "motion_control.h"
#include "test_golden_vectors_common.h"

void setUp() {}
void tearDown() {}

void test_protocol_golden_vectors() {
  proto_golden_test::run_all_protocol_golden_tests();
}

void test_board_a_pi_deadband_ramp_watchdog_and_estop() {
  motion_ctrl::MotionSupervisor sup;
  motion_ctrl::PwmDirOutput l_out{}, r_out{};
  bool wd_edge = false;

  // 1. Disarmed by default -> non-zero CMD produces zero PWM
  mcu_proto::CmdMsg cmd{1000.0f, -1000.0f};
  sup.on_cmd(cmd, 10);
  sup.step(20, 0.01f, 0, 0, &l_out, &r_out, &wd_edge);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, l_out.duty);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, r_out.duty);

  // 2. Arm and send positive/negative targets -> verify sign-magnitude DIR + deadband floor
  mcu_proto::ArmEstopMsg arm{mcu_proto::ACTION_ARM, 1};
  sup.on_arm_estop(arm, 30);
  TEST_ASSERT_TRUE(sup.armed());

  sup.on_cmd(cmd, 40);
  for (int i = 0; i < 15; ++i) {
    sup.step(40 + i * 10, 0.01f, 6, -6, &l_out, &r_out, &wd_edge);
  }
  TEST_ASSERT_GREATER_THAN_FLOAT(board_a_cfg::DEFAULT_DEADBAND_PWM, l_out.duty);
  TEST_ASSERT_TRUE(l_out.forward);
  TEST_ASSERT_GREATER_THAN_FLOAT(board_a_cfg::DEFAULT_DEADBAND_PWM, r_out.duty);
  TEST_ASSERT_FALSE(r_out.forward);

  // 3. 250 ms watchdog silence -> forces PWM duty to 0.0 and flags watchdog edge
  sup.step(40 + 300, 0.01f, 0, 0, &l_out, &r_out, &wd_edge);
  TEST_ASSERT_TRUE(wd_edge);
  TEST_ASSERT_TRUE(sup.watchdog_tripped());
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, l_out.duty);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, r_out.duty);

  // 4. ESTOP latches until explicit ARM with clear_latched=1
  mcu_proto::ArmEstopMsg estop{mcu_proto::ACTION_ESTOP, 0};
  sup.on_arm_estop(estop, 400);
  TEST_ASSERT_TRUE(sup.estop_latched());
  TEST_ASSERT_FALSE(sup.armed());

  mcu_proto::ArmEstopMsg arm_no_clr{mcu_proto::ACTION_ARM, 0};
  sup.on_arm_estop(arm_no_clr, 450);
  TEST_ASSERT_FALSE(sup.armed());

  sup.on_arm_estop(arm, 500);
  TEST_ASSERT_TRUE(sup.armed());
  TEST_ASSERT_FALSE(sup.estop_latched());
}

int main(int argc, char** argv) {
  (void)argc;
  (void)argv;
  UNITY_BEGIN();
  RUN_TEST(test_protocol_golden_vectors);
  RUN_TEST(test_board_a_pi_deadband_ramp_watchdog_and_estop);
  return UNITY_END();
}
