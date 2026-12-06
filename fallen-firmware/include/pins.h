// ============================================================================
//  pins.h — single source of truth for the Fallen pinout.
//  Every value here matches Section 2.1 of the blueprint exactly.
//  ESP32-S3-WROOM-1-N16R8: GPIO35/36/37 are owned by the Octal PSRAM and are
//  never referenced in this file on purpose.
// ============================================================================
#pragma once

#include <Arduino.h>

namespace pins {

// ---------------------------------------------------------------- DRV8833 --
constexpr int MOTOR_AIN1   = 4;   // pad 4   left  forward PWM
constexpr int MOTOR_AIN2   = 5;   // pad 5   left  reverse PWM
constexpr int MOTOR_BIN1   = 6;   // pad 6   right forward PWM
constexpr int MOTOR_BIN2   = 7;   // pad 7   right reverse PWM
constexpr int MOTOR_NSLEEP = 15;  // pad 8   active high enable
constexpr int MOTOR_NFAULT = 16;  // pad 9   active low fault (pulled up)

// --------------------------------------------------------------- encoders --
constexpr int ENC_L_A = 1;        // pad 39  PCNT unit 0
constexpr int ENC_L_B = 2;        // pad 38  PCNT unit 0
constexpr int ENC_R_A = 41;       // pad 34  PCNT unit 1
constexpr int ENC_R_B = 42;       // pad 35  PCNT unit 1

// ----------------------------------------------------------------- servos --
constexpr int SERVO_PAN  = 17;    // pad 10
constexpr int SERVO_TILT = 18;    // pad 11

// --------------------------------------------------------------- I2C bus ---
constexpr int I2C_SDA = 8;        // pad 12
constexpr int I2C_SCL = 9;        // pad 17
constexpr uint32_t I2C_HZ = 400000;

namespace addr {
constexpr uint8_t MPU6050 = 0x68;
constexpr uint8_t VL53L1X = 0x29;
}  // namespace addr

// ------------------------------------------------------- OV2640 DVP bus ----
constexpr int CAM_XCLK  = 10;     // pad 18  (33R series)
constexpr int CAM_PCLK  = 11;     // pad 19
constexpr int CAM_VSYNC = 12;     // pad 20
constexpr int CAM_HREF  = 13;     // pad 21
constexpr int CAM_SIOD  = 14;     // pad 22
constexpr int CAM_SIOC  = 21;     // pad 23
constexpr int CAM_D0    = 38;     // pad 31
constexpr int CAM_D1    = 39;     // pad 32
constexpr int CAM_D2    = 40;     // pad 33
constexpr int CAM_D3    = 47;     // pad 24
constexpr int CAM_D4    = 48;     // pad 25
constexpr int CAM_D5    = 43;     // pad 37  (UART0 TX — console is USB CDC)
constexpr int CAM_D6    = 44;     // pad 36  (UART0 RX)
constexpr int CAM_D7    = 45;     // pad 26  strapping: 10k pull-down fitted
// PWDN is hard-wired to GND (R17); RESET is an RC network. Driver pin = -1.
constexpr int CAM_PWDN  = -1;
constexpr int CAM_RESET = -1;
constexpr int CAM_XCLK_HZ = 20000000;

// --------------------------------------------------------------- battery ---
constexpr int  VBAT_ADC    = 3;   // pad 15  ADC1_CH2 (gated divider)
constexpr int  VBAT_EN     = 46;  // pad 16  drives 2N7002 gate
constexpr float VBAT_R_TOP = 100000.0f;
constexpr float VBAT_R_BOT = 33000.0f;
constexpr float VBAT_DIV   = (VBAT_R_TOP + VBAT_R_BOT) / VBAT_R_BOT;  // 4.0303
constexpr float VBAT_WARN  = 6.90f;   // 2S: 3.45 V/cell
constexpr float VBAT_CUTOFF= 6.40f;   // 2S: 3.20 V/cell — motors off
constexpr float VBAT_RESTORE = 7.10f; // must recover above this to re-arm

// ------------------------------------------------------------ boot button --
constexpr int BOOT_BTN = 0;       // pad 27

// --------------------------------------------------------------- LEDC map --
namespace ledc {
constexpr uint8_t CH_MOTOR_A1 = 0;
constexpr uint8_t CH_MOTOR_A2 = 1;
constexpr uint8_t CH_MOTOR_B1 = 2;
constexpr uint8_t CH_MOTOR_B2 = 3;
constexpr uint8_t CH_SERVO_PAN  = 4;
constexpr uint8_t CH_SERVO_TILT = 5;
constexpr uint32_t MOTOR_FREQ = 20000;
constexpr uint8_t  MOTOR_BITS = 10;   // 0..1023 duty
constexpr uint32_t SERVO_FREQ = 50;
constexpr uint8_t  SERVO_BITS = 14;   // 16384 steps over 20 ms
}  // namespace ledc

// --------------------------------------------------------- drive geometry --
constexpr float WHEEL_DIAMETER_MM = 30.0f;
constexpr float MOTOR_PPR         = 11.0f;   // N20 magnetic encoder
constexpr float GEAR_RATIO        = 100.0f;  // verify against your motors (§5.6)
constexpr float COUNTS_PER_REV    = MOTOR_PPR * GEAR_RATIO * 4.0f;  // quadrature x4
constexpr float TRACK_GAUGE_MM    = 155.0f;  // outer edge to outer edge
constexpr float MAX_RPM           = 300.0f;  // no-load at 6 V

// ----------------------------------------------------------- servo limits --
constexpr float PAN_MIN_DEG  = 0.0f;
constexpr float PAN_MAX_DEG  = 180.0f;
constexpr float TILT_MIN_DEG = -20.0f;
constexpr float TILT_MAX_DEG = 80.0f;
constexpr float SERVO_US_MIN = 500.0f;
constexpr float SERVO_US_MAX = 2500.0f;

}  // namespace pins
