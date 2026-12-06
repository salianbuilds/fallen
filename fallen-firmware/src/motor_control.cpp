#include "motor_control.h"

#include <driver/pcnt.h>
#include <math.h>

#include "pins.h"

namespace {

constexpr pcnt_unit_t UNIT_L = PCNT_UNIT_0;
constexpr pcnt_unit_t UNIT_R = PCNT_UNIT_1;
constexpr int16_t PCNT_HIGH_LIM = 30000;
constexpr int16_t PCNT_LOW_LIM  = -30000;
constexpr uint16_t PCNT_GLITCH_FILTER = 100;  // 100 * 12.5 ns = 1.25 us

void pcntInitUnit(pcnt_unit_t unit, int pinA, int pinB) {
  pcnt_config_t cfg = {};
  cfg.pulse_gpio_num = pinA;
  cfg.ctrl_gpio_num  = pinB;
  cfg.lctrl_mode     = PCNT_MODE_KEEP;    // B low  -> count on A
  cfg.hctrl_mode     = PCNT_MODE_REVERSE; // B high -> reverse direction
  cfg.pos_mode       = PCNT_COUNT_INC;    // rising edge of A
  cfg.neg_mode       = PCNT_COUNT_DEC;    // falling edge of A
  cfg.counter_h_lim  = PCNT_HIGH_LIM;
  cfg.counter_l_lim  = PCNT_LOW_LIM;
  cfg.unit           = unit;
  cfg.channel        = PCNT_CHANNEL_0;
  ESP_ERROR_CHECK(pcnt_unit_config(&cfg));

  // Second channel is not needed: channel 0 with ctrl_gpio already gives
  // full x4 quadrature decoding with direction.
  pcnt_set_filter_value(unit, PCNT_GLITCH_FILTER);
  pcnt_filter_enable(unit);
  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

int32_t pcntRead(pcnt_unit_t unit) {
  int16_t raw = 0;
  pcnt_get_counter_value(unit, &raw);
  return static_cast<int32_t>(raw);
}

float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

}  // namespace

MotorController g_motors;

void MotorController::begin() {
  pinMode(pins::MOTOR_NSLEEP, OUTPUT);
  digitalWrite(pins::MOTOR_NSLEEP, LOW);
  pinMode(pins::MOTOR_NFAULT, INPUT_PULLUP);

  ledcSetup(pins::ledc::CH_MOTOR_A1, pins::ledc::MOTOR_FREQ, pins::ledc::MOTOR_BITS);
  ledcSetup(pins::ledc::CH_MOTOR_A2, pins::ledc::MOTOR_FREQ, pins::ledc::MOTOR_BITS);
  ledcSetup(pins::ledc::CH_MOTOR_B1, pins::ledc::MOTOR_FREQ, pins::ledc::MOTOR_BITS);
  ledcSetup(pins::ledc::CH_MOTOR_B2, pins::ledc::MOTOR_FREQ, pins::ledc::MOTOR_BITS);
  ledcAttachPin(pins::MOTOR_AIN1, pins::ledc::CH_MOTOR_A1);
  ledcAttachPin(pins::MOTOR_AIN2, pins::ledc::CH_MOTOR_A2);
  ledcAttachPin(pins::MOTOR_BIN1, pins::ledc::CH_MOTOR_B1);
  ledcAttachPin(pins::MOTOR_BIN2, pins::ledc::CH_MOTOR_B2);
  ledcWrite(pins::ledc::CH_MOTOR_A1, 0);
  ledcWrite(pins::ledc::CH_MOTOR_A2, 0);
  ledcWrite(pins::ledc::CH_MOTOR_B1, 0);
  ledcWrite(pins::ledc::CH_MOTOR_B2, 0);

  pcntInitUnit(UNIT_L, pins::ENC_L_A, pins::ENC_L_B);
  pcntInitUnit(UNIT_R, pins::ENC_R_A, pins::ENC_R_B);

  // Battery divider gate starts disabled (it is also held low by the
  // strapping pull-down at reset).
  pinMode(pins::VBAT_EN, OUTPUT);
  digitalWrite(pins::VBAT_EN, LOW);
  analogSetPinAttenuation(pins::VBAT_ADC, ADC_11db);

  delay(2);
  digitalWrite(pins::MOTOR_NSLEEP, HIGH);  // release the H-bridges
  _lastUpdateUs = micros();
  _prevTicks[0] = pcntRead(UNIT_L);
  _prevTicks[1] = pcntRead(UNIT_R);
  Serial.println("[motor] DRV8833 enabled, PCNT running");
}

void MotorController::setGains(float kp, float ki, float kd) {
  _kp = kp;
  _ki = ki;
  _kd = kd;
  _iTerm[0] = 0.0f;
  _iTerm[1] = 0.0f;
}

void MotorController::setInversion(bool invertLeft, bool invertRight) {
  _inv[0] = invertLeft;
  _inv[1] = invertRight;
}

void MotorController::setTargets(float leftRpm, float rightRpm) {
  if (_cutoffLatched) {
    _dbg[0].targetRpm = 0.0f;
    _dbg[1].targetRpm = 0.0f;
    return;
  }
  _dbg[0].targetRpm = clampf(leftRpm, -_maxRpm, _maxRpm);
  _dbg[1].targetRpm = clampf(rightRpm, -_maxRpm, _maxRpm);
}

void MotorController::driveTank(float throttle, float steer) {
  throttle = clampf(throttle, -1.0f, 1.0f);
  steer    = clampf(steer, -1.0f, 1.0f);

  // Standard differential mix: steer > 0 turns right (left track faster).
  float left  = throttle + steer;
  float right = throttle - steer;

  // Desaturate proportionally instead of clipping, so the turn radius stays
  // linear even at full throttle.
  float peak = fmaxf(fabsf(left), fabsf(right));
  if (peak > 1.0f) {
    left  /= peak;
    right /= peak;
  }

  setTargets(left * _maxRpm, right * _maxRpm);
}

void MotorController::emergencyStop() {
  _dbg[0].targetRpm = 0.0f;
  _dbg[1].targetRpm = 0.0f;
  _iTerm[0] = 0.0f;
  _iTerm[1] = 0.0f;
  _brakeAll();
}

void MotorController::update() {
  const uint32_t nowUs = micros();
  float dt = (nowUs - _lastUpdateUs) * 1e-6f;
  if (dt <= 0.0f) dt = 1e-3f;
  if (dt > 0.2f) dt = 0.2f;  // recover from a stalled task without a huge jump
  _lastUpdateUs = nowUs;

  const int32_t ticks[2] = {pcntRead(UNIT_L), pcntRead(UNIT_R)};

  for (uint8_t s = 0; s < 2; ++s) {
    int32_t delta = ticks[s] - _prevTicks[s];
    // The 16-bit PCNT counter wraps at +-30000; unwrap delta by hand.
    if (delta > 20000) delta -= 32768;
    if (delta < -20000) delta += 32768;
    _prevTicks[s] = ticks[s];
    _dbg[s].totalTicks += delta;

    float revs = static_cast<float>(delta) / pins::COUNTS_PER_REV;
    float rpm = (revs / dt) * 60.0f;
    if (_inv[s]) rpm = -rpm;
    _dbg[s].measuredRpm = rpm;

    float duty = _pid(s, _dbg[s].targetRpm, _dbg[s].measuredRpm, dt);
    _dbg[s].duty = duty;
    _applyPwm(s, duty);
  }
}

float MotorController::_pid(uint8_t side, float target, float measured, float dt) {
  const float error = target - measured;

  // Anti-windup: integrate only while the output is not saturated inward.
  const bool saturated = fabsf(_dbg[side].duty) >= 0.995f;
  const bool pushing = (error * _dbg[side].duty) > 0.0f;
  if (!(saturated && pushing)) {
    _iTerm[side] += error * _ki * dt;
    _iTerm[side] = clampf(_iTerm[side], -1.0f, 1.0f);
  }

  const float derivative = (measured - _prevMeasured[side]) / dt;
  _prevMeasured[side] = measured;

  float out = (_kp * error) + _iTerm[side] - (_kd * derivative);
  _dbg[side].iTerm = _iTerm[side];

  // Feed-forward: if we want motion, start with a proportional bias so the
  // PID does not have to earn the whole duty cycle from zero every time.
  if (fabsf(target) > 1.0f) {
    out += (target / _maxRpm) * 0.15f;
  }

  // Deadband compensation: N20 gearboxes need ~12 % duty before they move.
  if (fabsf(out) > 0.01f) {
    out += (out > 0.0f ? 0.12f : -0.12f);
  }

  if (fabsf(target) < 0.5f) {
    _iTerm[side] = 0.0f;
    return 0.0f;  // command a full brake instead of hunting around zero
  }

  return clampf(out, -1.0f, 1.0f);
}

void MotorController::_applyPwm(uint8_t side, float duty) {
  const uint32_t maxDuty = (1u << pins::ledc::MOTOR_BITS) - 1;
  uint32_t magnitude = static_cast<uint32_t>(fabsf(duty) * maxDuty);
  if (magnitude > maxDuty) magnitude = maxDuty;

  const uint8_t chFwd = (side == 0) ? pins::ledc::CH_MOTOR_A1 : pins::ledc::CH_MOTOR_B1;
  const uint8_t chRev = (side == 0) ? pins::ledc::CH_MOTOR_A2 : pins::ledc::CH_MOTOR_B2;

  if (duty > 0.001f) {
    ledcWrite(chRev, 0);
    ledcWrite(chFwd, magnitude);
  } else if (duty < -0.001f) {
    ledcWrite(chFwd, 0);
    ledcWrite(chRev, magnitude);
  } else {
    ledcWrite(chFwd, 0);
    ledcWrite(chRev, 0);
  }
}

void MotorController::_brakeAll() {
  ledcWrite(pins::ledc::CH_MOTOR_A1, 0);
  ledcWrite(pins::ledc::CH_MOTOR_A2, 0);
  ledcWrite(pins::ledc::CH_MOTOR_B1, 0);
  ledcWrite(pins::ledc::CH_MOTOR_B2, 0);
}

bool MotorController::motorFault() const {
  return digitalRead(pins::MOTOR_NFAULT) == LOW;
}

float MotorController::readBatteryVolts() {
  digitalWrite(pins::VBAT_EN, HIGH);
  delay(5);  // let the 24.8k || 100nF node settle (tau = 2.5 ms)

  uint32_t sum_mv = 0;
  constexpr int kSamples = 16;
  for (int i = 0; i < kSamples; ++i) {
    sum_mv += analogReadMilliVolts(pins::VBAT_ADC);
    delayMicroseconds(200);
  }
  digitalWrite(pins::VBAT_EN, LOW);

  const float adcVolts = (sum_mv / static_cast<float>(kSamples)) / 1000.0f;
  const float packVolts = adcVolts * pins::VBAT_DIV;

  // Hysteresis latch so the rover cannot chatter at the cutoff boundary.
  if (packVolts < pins::VBAT_CUTOFF) {
    if (_lowSince == 0) _lowSince = millis();
    if (millis() - _lowSince > 500 && !_cutoffLatched) {
      _cutoffLatched = true;
      emergencyStop();
      Serial.printf("[battery] CUTOFF at %.2f V\n", packVolts);
    }
  } else if (packVolts > pins::VBAT_RESTORE) {
    _lowSince = 0;
    if (_cutoffLatched) {
      _cutoffLatched = false;
      Serial.printf("[battery] recovered at %.2f V\n", packVolts);
    }
  } else {
    _lowSince = 0;
  }

  return packVolts;
}
