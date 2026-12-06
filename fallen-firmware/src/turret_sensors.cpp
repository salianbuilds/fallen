#include "turret_sensors.h"

#include <Wire.h>
#include <math.h>

#include "pins.h"

namespace {

constexpr float SLEW_US_PER_TICK = 20.0f;   // 20 us per 10 ms  ->  2000 us/s
constexpr float SERVO_PERIOD_US = 20000.0f;
constexpr uint32_t SERVO_MAX_DUTY = (1u << pins::ledc::SERVO_BITS) - 1;
constexpr uint32_t SWEEP_SETTLE_MS = 45;    // servo travel + ToF timing budget
constexpr float    SWEEP_TOLERANCE_DEG = 1.2f;
constexpr float    FILTER_ALPHA = 0.98f;
constexpr uint16_t TOF_OUT_OF_RANGE = 8190;

float degToUs(float deg) {
  const float span = pins::SERVO_US_MAX - pins::SERVO_US_MIN;
  return pins::SERVO_US_MIN + (deg / 180.0f) * span;
}

float clampDeg(float deg, float lo, float hi) {
  if (deg < lo) return lo;
  if (deg > hi) return hi;
  return deg;
}

}  // namespace

TurretSensors g_turret;

bool TurretSensors::begin() {
  ledcSetup(pins::ledc::CH_SERVO_PAN, pins::ledc::SERVO_FREQ, pins::ledc::SERVO_BITS);
  ledcSetup(pins::ledc::CH_SERVO_TILT, pins::ledc::SERVO_FREQ, pins::ledc::SERVO_BITS);
  ledcAttachPin(pins::SERVO_PAN, pins::ledc::CH_SERVO_PAN);
  ledcAttachPin(pins::SERVO_TILT, pins::ledc::CH_SERVO_TILT);

  // Drive both servos to their mechanical centre before anything else so the
  // turret does not slam into a hard stop on power-up.
  _state.panDeg = _state.panCommandDeg = 90.0f;
  _state.tiltDeg = _state.tiltCommandDeg = 20.0f;
  _writeServo(pins::ledc::CH_SERVO_PAN, 90.0f, _panTrimUs);
  _writeServo(pins::ledc::CH_SERVO_TILT, 20.0f, _tiltTrimUs);
  delay(400);

  Wire.begin(pins::I2C_SDA, pins::I2C_SCL, pins::I2C_HZ);
  Wire.setTimeOut(20);

  // ---- Time of flight -----------------------------------------------------
  _state.tofOk = _tof.begin(pins::addr::VL53L1X, &Wire);
  if (_state.tofOk) {
    // 50 ms timing budget. The library's default distance mode is used;
    // the radar canvas scales to 2 m so anything beyond that clamps.
    _tof.setTimingBudget(50);
    _tof.startRanging();
    Serial.println("[tof] VL53L1X online, 50 ms timing budget");
  } else {
    Serial.println("[tof] NOT FOUND on 0x29 — radar disabled");
  }

  // ---- IMU ----------------------------------------------------------------
  _state.imuOk = _imu.begin(pins::addr::MPU6050, &Wire);
  if (_state.imuOk) {
    _imu.setAccelerometerRange(MPU6050_RANGE_4_G);
    _imu.setGyroRange(MPU6050_RANGE_500_DEG);
    _imu.setFilterBandwidth(MPU6050_BAND_44_HZ);

    // Estimate the Z-gyro bias over 200 samples so yaw does not drift on its own.
    sensors_event_t a, g, t;
    float sumZ = 0.0f;
    constexpr int kCalSamples = 200;
    for (int i = 0; i < kCalSamples; ++i) {
      _imu.getEvent(&a, &g, &t);
      sumZ += g.gyro.z;
      delay(4);
    }
    _gyroBiasZ = sumZ / static_cast<float>(kCalSamples);
    Serial.printf("[imu] MPU6050 online, gyro Z bias %.4f rad/s\n", _gyroBiasZ);
  } else {
    Serial.println("[imu] NOT FOUND on 0x68 — attitude disabled");
  }

  for (uint8_t i = 0; i < RADAR_BINS; ++i) {
    _sweepMinMm[i] = TOF_OUT_OF_RANGE;
    _publishedMm[i] = TOF_OUT_OF_RANGE;
  }
  return _state.tofOk || _state.imuOk;
}

void TurretSensors::setServoTrim(float panTrimUs, float tiltTrimUs) {
  _panTrimUs = panTrimUs;
  _tiltTrimUs = tiltTrimUs;
}

void TurretSensors::setPan(float deg) {
  _state.panCommandDeg = clampDeg(deg, pins::PAN_MIN_DEG, pins::PAN_MAX_DEG);
  if (_scanning) {
    _scanning = false;  // manual input cancels the sweep cleanly
    Serial.println("[turret] sweep cancelled by manual pan");
  }
}

void TurretSensors::setTilt(float deg) {
  _state.tiltCommandDeg = clampDeg(deg, pins::TILT_MIN_DEG, pins::TILT_MAX_DEG);
}

void TurretSensors::nudgePan(float deltaDeg) { setPan(_state.panCommandDeg + deltaDeg); }
void TurretSensors::nudgeTilt(float deltaDeg) { setTilt(_state.tiltCommandDeg + deltaDeg); }

void TurretSensors::setScanEnabled(bool enable) {
  if (enable == _scanning) return;
  _scanning = enable;
  _state.scanning = enable;
  if (enable) {
    _scanIndex = 0;
    _awaitingSettle = false;
    _scanPhaseStartMs = millis();
    for (uint8_t i = 0; i < RADAR_BINS; ++i) _sweepMinMm[i] = TOF_OUT_OF_RANGE;
    _state.panCommandDeg = pins::PAN_MIN_DEG;
    Serial.println("[turret] 180 deg sweep started");
  } else {
    _state.sweepProgress = 0;
    Serial.println("[turret] sweep stopped");
  }
}

void TurretSensors::update() {
  static uint32_t lastUs = 0;
  const uint32_t nowUs = micros();
  float dt = (nowUs - lastUs) * 1e-6f;
  if (lastUs == 0 || dt <= 0.0f) dt = 0.01f;
  if (dt > 0.1f) dt = 0.1f;
  lastUs = nowUs;

  _serviceSweep();
  _slew();

  _writeServo(pins::ledc::CH_SERVO_PAN, _state.panDeg, _panTrimUs);
  _writeServo(pins::ledc::CH_SERVO_TILT, _state.tiltDeg, _tiltTrimUs);

  _readToF();
  _readImu(dt);
}

void TurretSensors::_writeServo(uint8_t channel, float deg, float trimUs) {
  float us = degToUs(deg) + trimUs;
  us = fmaxf(pins::SERVO_US_MIN, fminf(pins::SERVO_US_MAX + 200.0f, us));
  const uint32_t duty = static_cast<uint32_t>((us / SERVO_PERIOD_US) * SERVO_MAX_DUTY);
  ledcWrite(channel, duty);
}

void TurretSensors::_slew() {
  // Limit the commanded-to-actual ramp so the MG90S never draws a stall spike
  // and the FPV image does not judder.
  const float maxStepDeg = (SLEW_US_PER_TICK / (pins::SERVO_US_MAX - pins::SERVO_US_MIN)) * 180.0f;

  const float dPan = _state.panCommandDeg - _state.panDeg;
  if (fabsf(dPan) <= maxStepDeg) {
    _state.panDeg = _state.panCommandDeg;
  } else {
    _state.panDeg += (dPan > 0.0f) ? maxStepDeg : -maxStepDeg;
  }

  const float dTilt = _state.tiltCommandDeg - _state.tiltDeg;
  if (fabsf(dTilt) <= maxStepDeg) {
    _state.tiltDeg = _state.tiltCommandDeg;
  } else {
    _state.tiltDeg += (dTilt > 0.0f) ? maxStepDeg : -maxStepDeg;
  }
}

void TurretSensors::_serviceSweep() {
  if (!_scanning) return;
  if (!_state.tofOk) return;

  const float targetDeg = pins::PAN_MIN_DEG + _scanIndex * RADAR_STEP_DEG;
  _state.panCommandDeg = targetDeg;

  const bool settled = fabsf(_state.panDeg - targetDeg) < SWEEP_TOLERANCE_DEG;
  const bool timedOut = (millis() - _scanPhaseStartMs) > (SWEEP_SETTLE_MS * 3);

  if (!_awaitingSettle) {
    _awaitingSettle = true;
    _scanPhaseStartMs = millis();
    return;
  }

  if (!settled && !timedOut) return;
  if ((millis() - _scanPhaseStartMs) < SWEEP_SETTLE_MS) return;

  // Record this bearing, keep the minimum return ever seen in the bin.
  if (_state.distanceMm < _sweepMinMm[_scanIndex]) {
    _sweepMinMm[_scanIndex] = _state.distanceMm;
  }
  _publishedMm[_scanIndex] = _sweepMinMm[_scanIndex];
  _state.sweepProgress = static_cast<uint8_t>((_scanIndex * 100) / (RADAR_BINS - 1));

  _awaitingSettle = false;
  ++_scanIndex;

  if (_scanIndex >= RADAR_BINS) {
    // Sweep finished: commit and immediately restart from 0 for a live plot.
    for (uint8_t i = 0; i < RADAR_BINS; ++i) {
      _publishedMm[i] = _sweepMinMm[i];
      _sweepMinMm[i] = TOF_OUT_OF_RANGE;
    }
    _scanIndex = 0;
    _state.sweepProgress = 0;
    _scanPhaseStartMs = millis();
  }
}

void TurretSensors::_readToF() {
  if (!_state.tofOk) return;

  const uint32_t now = millis();
  if (now - _tofLastPollMs < 20) return;  // poll at 50 Hz, not 100 Hz
  _tofLastPollMs = now;

  if (_tof.dataReady()) {
    int16_t d = _tof.distance();
    _tof.clearInterrupt();
    _tof.startRanging();

    // Adafruit_VL53L1X 3.x does not expose the per-measurement range status
    // (status 0 / sigma / signal / phase). It reports 8190 for a failed or
    // out-of-range measurement instead, so gate on the value and the
    // documented 30-4000 mm window; a dark cloth then plots as no-return
    // rather than a wall 40 mm away.
    const bool valid = (d > 30 && d < 4000);
    _state.rangeStatus = valid ? 0 : 1;
    _state.distanceMm = valid ? static_cast<uint16_t>(d) : TOF_OUT_OF_RANGE;
  }
}

void TurretSensors::_readImu(float dt) {
  if (!_state.imuOk) return;
  sensors_event_t a, g, temp;
  _imu.getEvent(&a, &g, &temp);

  const float ax = a.acceleration.x;
  const float ay = a.acceleration.y;
  const float az = a.acceleration.z;

  const float accelPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  const float accelRoll  = atan2f(ay, az) * RAD_TO_DEG;

  const float gyroPitch = g.gyro.y * RAD_TO_DEG;
  const float gyroRoll  = g.gyro.x * RAD_TO_DEG;
  const float gyroYaw   = g.gyro.z - _gyroBiasZ;

  _state.pitchDeg = FILTER_ALPHA * (_state.pitchDeg + gyroPitch * dt) + (1.0f - FILTER_ALPHA) * accelPitch;
  _state.rollDeg  = FILTER_ALPHA * (_state.rollDeg + gyroRoll * dt) + (1.0f - FILTER_ALPHA) * accelRoll;
  _state.yawDeg += gyroYaw * RAD_TO_DEG * dt;

  if (_state.yawDeg > 180.0f) _state.yawDeg -= 360.0f;
  if (_state.yawDeg < -180.0f) _state.yawDeg += 360.0f;
}

void TurretSensors::copyRadar(uint16_t *out) const {
  for (uint8_t i = 0; i < RADAR_BINS; ++i) out[i] = _publishedMm[i];
}
