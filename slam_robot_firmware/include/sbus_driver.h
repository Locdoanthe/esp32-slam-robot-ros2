#pragma once

#include <Arduino.h>
#include "robot_state.h"

struct TxCommand {
  float vx = 0.0f;       // m/s (da nhan speedScale)
  float vyaw = 0.0f;     // rad/s (da nhan speedScale)
  bool stickActive = false; // true khi can di chuyen/re lech khoi vi tri giua
  bool valid = false;    // true khi co song SBUS & khong failsafe
  uint8_t modeFromSwitch = MODE_PC_AUTO;
  uint8_t speedScalePct = 100;
};

class SbusDriver {
public:
  void begin();
  void update(const RobotConfig& cfg, TxCommand& outCmd);

private:
  bool parseFrame(const uint8_t* frame);
  static float normalizeStick(uint16_t raw, uint16_t deadband = 45);
  static float normalizeScale(uint16_t raw);

  uint8_t _buf[25] = {0};
  uint8_t _idx = 0;
  uint32_t _lastByteMs = 0;
  uint32_t _lastValidFrameMs = 0;
  uint32_t _lastStickActiveMs = 0;
  uint16_t _channels[16] = {0};
  bool _failsafe = true;
  bool _frameLost = false;
};
