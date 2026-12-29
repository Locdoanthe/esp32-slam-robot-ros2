#pragma once

#include <Arduino.h>
#include <Adafruit_INA219.h>
#include "robot_state.h"

class PowerMonitor {
public:
  bool begin();
  void update();

private:
  static int voltageToPercent3S(float v);

  Adafruit_INA219 _ina;
  bool _ok = false;
  bool _filtInit = false;
  float _voltFilt = 12.0f;
  uint32_t _lastSampleMs = 0;
};
