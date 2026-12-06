// ============================================================================
//  motor_control.h — DRV8833 differential drive, PCNT quadrature odometry,
//  100 Hz PID velocity loop, gated battery ADC with hysteresis cutoff.
// ============================================================================
#pragma once

#include <Arduino.h>
#include <stdint.h>

struct MotorDebug {
  float targetRpm = 0.0f;
  float measuredRpm = 0.0f;
  float duty = 0.0f;      // signed, -1.0 .. +1.0
  int32_t totalTicks = 0;
  float iTerm = 0.0f;
};

class MotorController {
 public:
  void begin();

  // Differential mix entry point. Values are wheel RPM (+ = forward).
  void setTargets(float leftRpm, float rightRpm);
  void driveTank(float throttle, float steer);  // throttle/steer in -1..+1
  void emergencyStop();

  // Call from the 100 Hz control task.
  void update();

  // Battery: enables the divider, samples, disables. Blocking ~3 ms.
  float readBatteryVolts();
  bool  batteryCritical() const { return _cutoffLatched; }
  bool  motorFault() const;

  MotorDebug left()  const { return _dbg[0]; }
  MotorDebug right() const { return _dbg[1]; }

  // Direction calibration (§5.6). Setting a flag negates that side.
  void setInversion(bool invertLeft, bool invertRight);
  void setGains(float kp, float ki, float kd);
  void setMaxRpm(float rpm) { _maxRpm = rpm; }

 private:
  float _pid(uint8_t side, float target, float measured, float dt);
  void  _applyPwm(uint8_t side, float duty);
  void  _brakeAll();

  MotorDebug _dbg[2];
  bool   _inv[2] = {false, false};
  float  _kp = 0.85f, _ki = 1.60f, _kd = 0.02f;
  float  _iTerm[2] = {0.0f, 0.0f};
  float  _prevMeasured[2] = {0.0f, 0.0f};
  int32_t _prevTicks[2] = {0, 0};
  float  _maxRpm = 300.0f;
  uint32_t _lastUpdateUs = 0;
  bool   _cutoffLatched = false;
  uint32_t _lowSince = 0;
};

// Shared singleton — defined in motor_control.cpp.
extern MotorController g_motors;
