// ============================================================================
//  turret_sensors.h — pan/tilt servos with slew limiting, VL53L1X continuous
//  ranging, MPU6050 complementary attitude filter, and the 180 deg radar sweep.
// ============================================================================
#pragma once

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_VL53L1X.h>
#include <Arduino.h>

constexpr uint8_t RADAR_BINS = 91;         // one bin per 2 degrees
constexpr float   RADAR_STEP_DEG = 180.0f / (RADAR_BINS - 1);

struct TurretState {
  float panDeg = 90.0f;
  float tiltDeg = 20.0f;
  float panCommandDeg = 90.0f;
  float tiltCommandDeg = 20.0f;
  uint16_t distanceMm = 8190;
  uint8_t rangeStatus = 0;
  float pitchDeg = 0.0f;
  float rollDeg = 0.0f;
  float yawDeg = 0.0f;
  bool imuOk = false;
  bool tofOk = false;
  bool scanning = false;
  uint8_t sweepProgress = 0;  // 0..100
};

class TurretSensors {
 public:
  bool begin();
  void update();  // call at 100 Hz, never blocks

  void setPan(float deg);
  void setTilt(float deg);
  void nudgePan(float deltaDeg);
  void nudgeTilt(float deltaDeg);

  void setScanEnabled(bool enable);
  bool scanning() const { return _scanning; }

  // Copies the most recently completed sweep into `out` (RADAR_BINS values,
  // 8190 = no return). While a sweep is in progress the completed half is
  // already valid, so the radar plot fills in live.
  void copyRadar(uint16_t *out) const;

  TurretState state() const { return _state; }

  // Calibration helpers (see Section 5.7).
  void setServoTrim(float panTrimUs, float tiltTrimUs);

 private:
  void _writeServo(uint8_t channel, float deg, float trimUs);
  void _slew();
  void _serviceSweep();
  void _readToF();
  void _readImu(float dt);

  TurretState _state;
  Adafruit_VL53L1X _tof;
  Adafruit_MPU6050 _imu;

  bool _scanning = false;
  uint8_t _scanIndex = 0;
  uint32_t _scanPhaseStartMs = 0;
  bool _awaitingSettle = false;
  uint16_t _sweepMinMm[RADAR_BINS];
  uint16_t _publishedMm[RADAR_BINS];

  float _panTrimUs = 0.0f;
  float _tiltTrimUs = 0.0f;
  float _gyroBiasZ = 0.0f;
  uint32_t _tofLastPollMs = 0;
};

extern TurretSensors g_turret;
