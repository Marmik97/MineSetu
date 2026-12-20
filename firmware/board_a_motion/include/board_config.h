#ifndef MINESETU_BOARD_A_CONFIG_H_
#define MINESETU_BOARD_A_CONFIG_H_

// Board A (Motion: MDDS5 dual motor driver + 2x quadrature encoders + BNO085 6-DOF IMU + battery monitor).
// EVERY pin assignment, clock rate, divider ratio, and control gain below is ASSUMED and must be verified
// against the physical harness before powering the motor stage (see docs/CALIBRATION.md on hardware branch).

#include <stdint.h>

namespace board_a_cfg {

// Pi <-> Board A UART link (Serial1 on dedicated GPIO pins so USB-CDC remains free for debug/flashing)
static constexpr uint32_t PI_UART_BAUD = 921600;       // ASSUMED 921600 8N1
static constexpr int PIN_PI_UART_RX = 18;              // ASSUMED ESP32-S3 GPIO18 <- Pi 5 UART0 TX (GPIO14)
static constexpr int PIN_PI_UART_TX = 17;              // ASSUMED ESP32-S3 GPIO17 -> Pi 5 UART0 RX (GPIO15)

// Cytron MDDS5 dual channel driver in sign-magnitude (PWM + DIR) mode at 20 kHz
static constexpr int PIN_MOTOR_L_PWM = 4;              // ASSUMED GPIO4 -> MDDS5 AN1 (PWM Left)
static constexpr int PIN_MOTOR_L_DIR = 5;              // ASSUMED GPIO5 -> MDDS5 IN1 (DIR Left)
static constexpr int PIN_MOTOR_R_PWM = 6;              // ASSUMED GPIO6 -> MDDS5 AN2 (PWM Right)
static constexpr int PIN_MOTOR_R_DIR = 7;              // ASSUMED GPIO7 -> MDDS5 IN2 (DIR Right)
static constexpr bool MOTOR_L_DIR_INVERT = false;      // ASSUMED polarity (verify wheels off ground)
static constexpr bool MOTOR_R_DIR_INVERT = false;      // ASSUMED polarity (verify wheels off ground)

static constexpr uint32_t MOTOR_PWM_FREQ_HZ = 20000;   // ASSUMED 20 kHz ultrasonic PWM for MDDS5
static constexpr uint8_t MOTOR_PWM_RES_BITS = 10;      // 10-bit duty (0..1023) at 20 kHz
static constexpr uint32_t MOTOR_PWM_MAX_DUTY = (1u << MOTOR_PWM_RES_BITS) - 1u;
static constexpr uint8_t LEDC_CH_LEFT = 0;
static constexpr uint8_t LEDC_CH_RIGHT = 1;

// Optical quadrature encoders decoded by ESP32-S3 hardware PCNT peripheral (4x quadrature mode)
static constexpr int PIN_ENC_L_A = 15;                 // ASSUMED GPIO15 <- Left Encoder Channel A (3.3 V level)
static constexpr int PIN_ENC_L_B = 16;                 // ASSUMED GPIO16 <- Left Encoder Channel B (3.3 V level)
static constexpr int PIN_ENC_R_A = 1;                  // ASSUMED GPIO1  <- Right Encoder Channel A (3.3 V level)
static constexpr int PIN_ENC_R_B = 2;                  // ASSUMED GPIO2  <- Right Encoder Channel B (3.3 V level)
static constexpr int8_t ENC_L_SIGN = 1;                // ASSUMED +1 forward count polarity
static constexpr int8_t ENC_R_SIGN = 1;                // ASSUMED +1 forward count polarity
static constexpr uint32_t PCNT_GLITCH_FILTER_NS = 2500; // ASSUMED 2.5 us hardware glitch filter (ESP-IDF 5 pulse_cnt)
static constexpr uint16_t PCNT_GLITCH_FILTER_APB = 200; // ASSUMED ~2.5 us glitch filter fallback (Arduino-ESP32 2.x)

// BNO085 6-DOF IMU on I2C0 (gyro + accel only; magnetometer disabled inside mine tunnels)
static constexpr int PIN_I2C_SDA = 8;                  // ASSUMED GPIO8 -> BNO085 SDA
static constexpr int PIN_I2C_SCL = 9;                  // ASSUMED GPIO9 -> BNO085 SCL
static constexpr int PIN_BNO085_RESET = -1;            // ASSUMED tied high / RC reset (-1 = unused)
static constexpr uint32_t I2C_CLOCK_HZ = 400000;       // ASSUMED 400 kHz Fast-Mode I2C
static constexpr uint8_t BNO085_I2C_ADDR = 0x4A;       // Stated hardware fact: BNO085 on 0x4A
static constexpr uint32_t IMU_REPORT_INTERVAL_US = 10000; // 100 Hz SH-2 gyro & accel reports

// Battery bus voltage divider monitor on ADC1
static constexpr int PIN_BATTERY_ADC = 10;             // ASSUMED GPIO10 (ADC1_CH9)
static constexpr float BATTERY_DIVIDER_RATIO = 5.70f;  // ASSUMED (47k + 10k) / 10k divider (12.6 V -> 2.21 V)
static constexpr uint16_t BATTERY_UNDERVOLT_MV = 9800; // ASSUMED 9.8 V under-voltage fault threshold (0 = ignore if disconnected < 2 V)

// Loop & telemetry timing
static constexpr uint32_t CONTROL_RATE_HZ = 100;       // 100 Hz velocity estimate + PI loop + BNO085 poll
static constexpr uint32_t STATE_RATE_HZ = 50;          // 50 Hz STATE frame TX
static constexpr uint32_t HEARTBEAT_RATE_HZ = 10;      // 10 Hz HEARTBEAT TX

// Velocity estimator & closed-loop PI + feedforward defaults (overridable at runtime via MSG_CONFIG)
static constexpr float VEL_LPF_ALPHA = 0.35f;          // ASSUMED 100 Hz exponential LPF smoothing factor (0..1)
static constexpr float FULL_SCALE_TICKS_PER_S = 2200.0f; // ASSUMED full-scale wheel speed [ticks/s] (~0.60 m/s ceiling)
static constexpr float DEFAULT_KP = 0.45f;             // ASSUMED proportional gain
static constexpr float DEFAULT_KI = 1.20f;             // ASSUMED integral gain [1/s]
static constexpr float DEFAULT_KF = 0.80f;             // ASSUMED feedforward gain
static constexpr float DEFAULT_MAX_ACCEL_TICKS_S2 = 4500.0f; // ASSUMED wheel ramp [ticks/s^2]
static constexpr float DEFAULT_DEADBAND_PWM = 0.06f;   // ASSUMED static friction deadband compensation [0..0.30]
static constexpr uint16_t DEFAULT_WATCHDOG_MS = 250;   // 250 ms command/heartbeat watchdog -> PWM zero
static constexpr uint8_t DEFAULT_CLOSED_LOOP = 1;

}  // namespace board_a_cfg

#endif  // MINESETU_BOARD_A_CONFIG_H_
