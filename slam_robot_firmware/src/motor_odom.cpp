#include "motor_odom.h"
#include "pins.h"
#include <math.h>

static constexpr float RPM_EMA_ALPHA = 0.35f;

void MotorOdomController::pwmAttach(uint8_t pin) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
#else
  _pinCh[pin] = _nextCh;
  ledcSetup(_nextCh, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcAttachPin(pin, _nextCh);
  _nextCh++;
#endif
}

void MotorOdomController::pwmWrite(uint8_t pin, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(_pinCh[pin], duty);
#endif
}

// Slow Decay cho DRV8870: 0 = phanh (IN1=HIGH, IN2=HIGH)
void MotorOdomController::driveMotor(const Wheel& w, int cmd, int8_t dir) {
  cmd = constrain(cmd * (int)dir, -255, 255);
  int mag = abs(cmd);
  if (cmd == 0) {
    pwmWrite(w.in1, 255);
    pwmWrite(w.in2, 255);
    return;
  }
  if (cmd > 0) {
    pwmWrite(w.in1, 255);
    pwmWrite(w.in2, 255 - mag);
  } else {
    pwmWrite(w.in1, 255 - mag);
    pwmWrite(w.in2, 255);
  }
}

void MotorOdomController::begin() {
  _left.in1  = PIN_MOT_L_IN1;
  _left.in2  = PIN_MOT_L_IN2;
  _right.in1 = PIN_MOT_R_IN1;
  _right.in2 = PIN_MOT_R_IN2;

  pwmAttach(_left.in1);
  pwmAttach(_left.in2);
  pwmAttach(_right.in1);
  pwmAttach(_right.in2);
  emergencyBrake();

  // Pull-up ngoai 9.1K da co tren mach -> tat pull-up noi
  ESP32Encoder::useInternalWeakPullResistors = puType::none;
  _left.enc.attachFullQuad(PIN_ENC_L_A, PIN_ENC_L_B);
  _right.enc.attachFullQuad(PIN_ENC_R_A, PIN_ENC_R_B);
  _left.enc.setFilter(1023);
  _right.enc.setFilter(1023);
  _left.enc.clearCount();
  _right.enc.clearCount();

  _left.prevTicks = 0;
  _right.prevTicks = 0;
  _lastOdomTicksL = 0;
  _lastOdomTicksR = 0;
}

void MotorOdomController::emergencyBrake() {
  _left.targetRpm = 0.0f;
  _right.targetRpm = 0.0f;
  _left.integ = 0.0f;
  _right.integ = 0.0f;
  _left.pwm = 0;
  _right.pwm = 0;
  pwmWrite(_left.in1, 255);
  pwmWrite(_left.in2, 255);
  pwmWrite(_right.in1, 255);
  pwmWrite(_right.in2, 255);
}

void MotorOdomController::clearFaults() {
  _left.fault = false;
  _left.badCount = 0;
  _left.stallCount = 0;
  _right.fault = false;
  _right.badCount = 0;
  _right.stallCount = 0;
}

void MotorOdomController::updateWheelPid(Wheel& w, float dt, const RobotConfig& cfg, int8_t dir, int8_t encSign) {
  int64_t ticks = w.enc.getCount() * (int64_t)encSign;
  int64_t dTicks = ticks - w.prevTicks;
  float rawRpm = ((float)dTicks / cfg.ticksPerRev) / dt * 60.0f;
  w.prevTicks = ticks;
  w.rpm += RPM_EMA_ALPHA * (rawRpm - w.rpm);

  // Tu phuc hoi co suc khoe LCD khi encoder da dem xung dung chieu (hoac xoay banh bang tay >= 8 xung)
  if (!w.diagOk) {
    bool validDriven = (fabsf(w.targetRpm) >= 5.0f) && ((w.targetRpm * rawRpm) > 25.0f);
    bool validHandTurn = (fabsf(w.targetRpm) < 0.8f) && (llabs(dTicks) >= 8);
    if (validDriven || validHandTurn) {
      w.diagOk = true;
    }
  }

  if (w.fault || fabsf(w.targetRpm) < 0.8f) {
    w.integ = 0.0f;
    w.prevErr = 0.0f;
    w.pwm = 0;
    w.badCount = 0;
    w.stallCount = 0;
    driveMotor(w, 0, dir);
    return;
  }

  float err = w.targetRpm - w.rpm;
  float deriv = (err - w.prevErr) / dt;
  w.prevErr = err;

  float kff = 255.0f / cfg.maxRpm;
  float preOut = kff * w.targetRpm + cfg.kp * err + w.integ + cfg.kd * deriv;

  // Conditional anti-windup: chi tich phan neu chua bao hoa +-255 hoac dang keo nguoc lai
  bool satHigh = (preOut >= 255.0f) && (err > 0.0f);
  bool satLow  = (preOut <= -255.0f) && (err < 0.0f);
  if (!satHigh && !satLow) {
    w.integ += cfg.ki * err * dt;
    w.integ = constrain(w.integ, -180.0f, 180.0f);
  }

  float out = kff * w.targetRpm + cfg.kp * err + w.integ + cfg.kd * deriv;
  w.pwm = constrain((int)roundf(out), -255, 255);
  driveMotor(w, w.pwm, dir);

  // 1) Bao ve encoder nguoc dau > 0.8s (40 chu ky o 50Hz)
  if ((w.targetRpm * w.rpm < 0.0f) && (fabsf(w.rpm) > 8.0f)) {
    if (++w.badCount >= (int)(800 / CONTROL_PERIOD_MS)) {
      w.fault = true;
      w.diagOk = false;
    }
  } else {
    w.badCount = 0;
  }

  // 2) Phat hien mat/khong co encoder (da co nguon 12V & cap PWM >= 75 ma khong nhay xung > 1.0s)
  bool hasMotorPower = (!g_robot.power.inaOk) || (g_robot.power.voltageV >= 6.0f);
  if (hasMotorPower && fabsf(w.targetRpm) >= 12.0f && abs(w.pwm) >= 75 && fabsf(w.rpm) < 1.2f) {
    if (++w.stallCount >= (int)(1000 / CONTROL_PERIOD_MS)) {
      w.fault = true;
      w.diagOk = false;
    }
  } else {
    w.stallCount = 0;
  }
}

void MotorOdomController::integrateOdometry(float dt, const RobotConfig& cfg) {
  if (g_robot.resetOdomReq) {
    _odomX = 0.0;
    _odomY = 0.0;
    _odomTheta = 0.0;
    g_robot.resetOdomReq = false;
  }

  int64_t dTicksL = _left.prevTicks - _lastOdomTicksL;
  int64_t dTicksR = _right.prevTicks - _lastOdomTicksR;
  _lastOdomTicksL = _left.prevTicks;
  _lastOdomTicksR = _right.prevTicks;

  double circumference = 2.0 * M_PI * (double)cfg.wheelRadius;
  double dLeft  = ((double)dTicksL / (double)cfg.ticksPerRev) * circumference;
  double dRight = ((double)dTicksR / (double)cfg.ticksPerRev) * circumference;

  double dCenter = 0.5 * (dLeft + dRight);
  double dTheta  = (dRight - dLeft) / (double)cfg.wheelSeparation;

  double midTheta = _odomTheta + 0.5 * dTheta;
  _odomX     += dCenter * cos(midTheta);
  _odomY     += dCenter * sin(midTheta);
  _odomTheta += dTheta;
  while (_odomTheta > M_PI)  _odomTheta -= 2.0 * M_PI;
  while (_odomTheta < -M_PI) _odomTheta += 2.0 * M_PI;

  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.odom.x = _odomX;
  g_robot.odom.y = _odomY;
  g_robot.odom.theta = _odomTheta;
  g_robot.odom.vx = (float)(dCenter / dt);
  g_robot.odom.vyaw = (float)(dTheta / dt);
  g_robot.odom.sampleMs = millis();
  g_robot.odom.fresh = true;
  portEXIT_CRITICAL(&g_robot.stateMux);
}

void MotorOdomController::step(float dt, const RobotConfig& cfg, const TxCommand& txCmd) {
  uint32_t now = millis();

  // Khi dang nap OTA -> phanh dung an toan tuyet doi
  if (g_robot.otaModeActive) {
    emergencyBrake();
    updateWheelPid(_left, dt, cfg, cfg.dirLeft, cfg.encSignLeft);
    updateWheelPid(_right, dt, cfg, cfg.dirRight, cfg.encSignRight);
    integrateOdometry(dt, cfg);
    return;
  }

  // Kiem tra lenh test motor/PID tu Serial (co timeout an toan)
  bool serialTest = false;
  float testRpmL = 0.0f, testRpmR = 0.0f;
  portENTER_CRITICAL(&g_robot.stateMux);
  if (g_robot.serialTestActive) {
    if ((int32_t)(g_robot.serialTestUntilMs - now) > 0) {
      serialTest = true;
      testRpmL = g_robot.serialTestRpmL;
      testRpmR = g_robot.serialTestRpmR;
    } else {
      g_robot.serialTestActive = false;
    }
  }
  portEXIT_CRITICAL(&g_robot.stateMux);

  float rpmL = 0.0f;
  float rpmR = 0.0f;
  bool txOverriding = false;

  if (serialTest) {
    rpmL = constrain(testRpmL, -cfg.maxRpm, cfg.maxRpm);
    rpmR = constrain(testRpmR, -cfg.maxRpm, cfg.maxRpm);
  } else {
    // Neu SBUS duoc bat va co song hop le -> cong tac 3 nac TX quyet dinh mode
    if (txCmd.valid) {
      g_robot.controlMode = txCmd.modeFromSwitch;
    }
    uint8_t mode = g_robot.controlMode;

    // Lay lenh /cmd_vel moi nhat tu PC
    float pcVx = 0.0f, pcVyaw = 0.0f;
    uint32_t lastPcMs = 0;
    portENTER_CRITICAL(&g_robot.stateMux);
    pcVx = g_robot.cmdVelVx;
    pcVyaw = g_robot.cmdVelVyaw;
    lastPcMs = g_robot.lastCmdVelMs;
    portEXIT_CRITICAL(&g_robot.stateMux);

    bool pcFresh = (lastPcMs > 0) && ((now - lastPcMs) <= FAILSAFE_TIMEOUT_MS);

    float cmdVx = 0.0f;
    float cmdVyaw = 0.0f;

    if (mode == MODE_PC_AUTO) {
      if (pcFresh) {
        cmdVx = pcVx;
        cmdVyaw = pcVyaw;
      }
    } else if (mode == MODE_HYBRID) {
      if (txCmd.valid && txCmd.stickActive) {
        cmdVx = txCmd.vx;
        cmdVyaw = txCmd.vyaw;
        txOverriding = true;
      } else if (pcFresh) {
        cmdVx = pcVx;
        cmdVyaw = pcVyaw;
      }
    } else {
      if (txCmd.valid) {
        cmdVx = txCmd.vx;
        cmdVyaw = txCmd.vyaw;
        txOverriding = txCmd.stickActive;
      }
    }

    // Quy doi Differential Drive (vx, vyaw) -> RPM banh trai / phai
    float vLeft  = cmdVx - (cmdVyaw * cfg.wheelSeparation * 0.5f);
    float vRight = cmdVx + (cmdVyaw * cfg.wheelSeparation * 0.5f);
    float radSecToRpm = 60.0f / (2.0f * (float)M_PI * cfg.wheelRadius);
    rpmL = vLeft * radSecToRpm;
    rpmR = vRight * radSecToRpm;

    float peak = fmaxf(fabsf(rpmL), fabsf(rpmR));
    if (peak > cfg.maxRpm) {
      float ratio = cfg.maxRpm / peak;
      rpmL *= ratio;
      rpmR *= ratio;
    }
  }

  // Tu dong xoa loi neu lenh dung ve 0
  if (fabsf(rpmL) < 0.8f && fabsf(rpmR) < 0.8f) {
    clearFaults();
  }

  // Neu 1 ben bi loi encoder -> phanh ca 2 banh de xe khong xoay tron 1 banh
  if (_left.fault || _right.fault) {
    rpmL = 0.0f;
    rpmR = 0.0f;
  }

  _left.targetRpm = rpmL;
  _right.targetRpm = rpmR;

  updateWheelPid(_left, dt, cfg, cfg.dirLeft, cfg.encSignLeft);
  updateWheelPid(_right, dt, cfg, cfg.dirRight, cfg.encSignRight);
  integrateOdometry(dt, cfg);

  // Xuat telemetry dong co
  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.sbus.txOverriding = txOverriding;
  g_robot.motor.targetRpmL = _left.targetRpm;
  g_robot.motor.targetRpmR = _right.targetRpm;
  g_robot.motor.rpmL = _left.rpm;
  g_robot.motor.rpmR = _right.rpm;
  g_robot.motor.pwmL = _left.pwm;
  g_robot.motor.pwmR = _right.pwm;
  g_robot.motor.encLeftOk = _left.diagOk;
  g_robot.motor.encRightOk = _right.diagOk;
  g_robot.rawTicksL = _left.prevTicks;
  g_robot.rawTicksR = _right.prevTicks;
  portEXIT_CRITICAL(&g_robot.stateMux);
}
