#pragma once

#include <Arduino.h>
#include "robot_state.h"

class ImuDriver {
public:
  bool begin(bool quiet = false);
  void calibrateGyroBlocking(uint16_t samples = 300); // chi dung trong setup() truoc khi chay PID
  void startAsyncCalibration(uint16_t samples = 200); // non-blocking, an toan trong controlTask
  void sample(); // goi o 200 Hz

private:
  bool writeReg(uint8_t reg, uint8_t val);
  bool readBytes(uint8_t reg, uint8_t* buf, size_t len);
  bool readRaw(int16_t& ax, int16_t& ay, int16_t& az, int16_t& gx, int16_t& gy, int16_t& gz);

  uint8_t _addr = 0x68;
  uint8_t _whoAmI = 0;
  bool _ready = false;
  bool _filterInit = false;
  bool _missingLogged = false;

  // Non-blocking runtime gyro calibration state
  bool _calibrating = false;
  uint16_t _calibTarget = 0;
  uint16_t _calibCount = 0;
  double _calibSumX = 0.0, _calibSumY = 0.0, _calibSumZ = 0.0;

  float _gyroBiasX = 0.0f;
  float _gyroBiasY = 0.0f;
  float _gyroBiasZ = 0.0f;

  float _fax = 0.0f, _fay = 0.0f, _faz = 0.0f;
  float _fgx = 0.0f, _fgy = 0.0f, _fgz = 0.0f;

  int _errCount = 0;
  uint32_t _lastHzMs = 0;
  int _sampleCount = 0;
};
