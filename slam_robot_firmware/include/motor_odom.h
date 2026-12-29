#pragma once

#include <Arduino.h>
#include <ESP32Encoder.h>
#include "robot_state.h"
#include "sbus_driver.h"

class MotorOdomController {
public:
  void begin();
  void step(float dt, const RobotConfig& cfg, const TxCommand& txCmd);
  void emergencyBrake();
  void clearFaults();

private:
  struct Wheel {
    ESP32Encoder enc;
    uint8_t in1 = 0;
    uint8_t in2 = 0;
    int64_t prevTicks = 0;
    float rpm = 0.0f;
    float targetRpm = 0.0f;
    float integ = 0.0f;
    float prevErr = 0.0f;
    int pwm = 0;
    int badCount = 0;
    int stallCount = 0;
    bool fault = false;   // ngat motor tam thoi cho lenh hien tai
    bool diagOk = true;   // trang thai suc khoe encoder hien thi tren LCD/Web (giu DO + ! den khi co xung)
  };

  void pwmAttach(uint8_t pin);
  void pwmWrite(uint8_t pin, uint32_t duty);
  void driveMotor(const Wheel& w, int cmd, int8_t dir);
  void updateWheelPid(Wheel& w, float dt, const RobotConfig& cfg, int8_t dir, int8_t encSign);
  void integrateOdometry(float dt, const RobotConfig& cfg);

  Wheel _left;
  Wheel _right;
  int64_t _lastOdomTicksL = 0;
  int64_t _lastOdomTicksR = 0;
  double _odomX = 0.0;
  double _odomY = 0.0;
  double _odomTheta = 0.0;

  uint8_t _pinCh[40] = {0};
  uint8_t _nextCh = 0;
};
