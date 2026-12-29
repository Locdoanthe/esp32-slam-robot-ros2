#pragma once

#include <Arduino.h>
#include <LDS_YDLIDAR_X2_X2L.h>
#include "robot_state.h"

class LidarDriver {
public:
  static constexpr int SCAN_POINTS = 360;

  void begin();
  void loop();
  void setEnabled(bool enabled);

  // Lay ban quet moi nhat da chot (return true neu co ban quet moi)
  bool consumeScan(float* outRanges360, float& outScanTimeSec);

private:
  static void onScanPoint(float angleDeg, float distMm, float quality, bool scanCompleted);
  static void onMotorPin(float value, LDS::lds_pin_t lidarPin);
  static int onSerialRead();

  void handlePoint(float angleDeg, float distMm, bool scanCompleted);
  void clearBuffer();

  static LidarDriver* _instance;

  LDS_YDLIDAR_X2_X2L _lidar;
  float _workRanges[SCAN_POINTS];
  float _readyRanges[SCAN_POINTS];
  bool _scanReady = false;
  bool _motorOn = false;
  float _lastAngle = 0.0f;
  int _revPoints = 0;       // diem co vat can hop le (0.12..8.0 m)
  int _totalSamplesRev = 0; // tong so tia nhan duoc trong vong (ke ca tia >8m / 0mm)

  uint32_t _lastScanDoneMs = 0;
  float _lastScanDurationSec = 0.14f;
  uint32_t _lastStatsMs = 0;
  int _scansInWindow = 0;
  int _pointsInWindow = 0;
  uint32_t _lastByteMs = 0;
};
