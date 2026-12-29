#include "sbus_driver.h"
#include "pins.h"
#include <math.h>

static HardwareSerial SbusSerial(1);

// Gia tri chuan SBUS (FrSky / Futaba / STM32 RX.pdf)
static constexpr uint16_t SBUS_MIN = 172;
static constexpr uint16_t SBUS_MID = 992;
static constexpr uint16_t SBUS_MAX = 1811;

void SbusDriver::begin() {
  // UART1 RX tren GPIO16 (RX2 dang trong), 100000 baud 8E2, dao logic cho SBUS2
  // SBUS2 qua Q1 (2SC1815) idle o muc LOW -> bat pulldown de chan GPIO16 khong bat nhieu khi chua cam RX
  SbusSerial.setRxBufferSize(256);
  SbusSerial.begin(SBUS_BAUDRATE, SERIAL_8E2, PIN_SBUS_RX, -1, SBUS_INVERT_RX);
  pinMode(PIN_SBUS_RX, INPUT_PULLDOWN);
  for (int i = 0; i < 16; i++) _channels[i] = SBUS_MID;
  _failsafe = true;
  _frameLost = false;
  _idx = 0;
}

bool SbusDriver::parseFrame(const uint8_t* f) {
  if (f[0] != 0x0F) return false;
  // Footer chuan SBUS = 0x00, SBUS2 co the la 0x04/0x14/0x24/0x34
  if (f[24] != 0x00 && (f[24] & 0x0F) != 0x04) return false;

  _channels[0]  = (uint16_t)((f[1]       | f[2]  << 8) & 0x07FF);
  _channels[1]  = (uint16_t)((f[2]  >> 3 | f[3]  << 5) & 0x07FF);
  _channels[2]  = (uint16_t)((f[3]  >> 6 | f[4]  << 2 | f[5] << 10) & 0x07FF);
  _channels[3]  = (uint16_t)((f[5]  >> 1 | f[6]  << 7) & 0x07FF);
  _channels[4]  = (uint16_t)((f[6]  >> 4 | f[7]  << 4) & 0x07FF);
  _channels[5]  = (uint16_t)((f[7]  >> 7 | f[8]  << 1 | f[9] << 9) & 0x07FF);
  _channels[6]  = (uint16_t)((f[9]  >> 2 | f[10] << 6) & 0x07FF);
  _channels[7]  = (uint16_t)((f[10] >> 5 | f[11] << 3) & 0x07FF);
  _channels[8]  = (uint16_t)((f[12]      | f[13] << 8) & 0x07FF);
  _channels[9]  = (uint16_t)((f[13] >> 3 | f[14] << 5) & 0x07FF);
  _channels[10] = (uint16_t)((f[14] >> 6 | f[15] << 2 | f[16] << 10) & 0x07FF);
  _channels[11] = (uint16_t)((f[16] >> 1 | f[17] << 7) & 0x07FF);
  _channels[12] = (uint16_t)((f[17] >> 4 | f[18] << 4) & 0x07FF);
  _channels[13] = (uint16_t)((f[18] >> 7 | f[19] << 1 | f[20] << 9) & 0x07FF);
  _channels[14] = (uint16_t)((f[20] >> 2 | f[21] << 6) & 0x07FF);
  _channels[15] = (uint16_t)((f[21] >> 5 | f[22] << 3) & 0x07FF);

  _frameLost = (f[23] & 0x04) != 0;
  _failsafe  = (f[23] & 0x08) != 0;
  return true;
}

float SbusDriver::normalizeStick(uint16_t raw, uint16_t deadband) {
  int diff = (int)raw - (int)SBUS_MID;
  if (abs(diff) <= (int)deadband) return 0.0f;
  float halfRange = (float)(SBUS_MAX - SBUS_MID);
  float val = (float)(diff > 0 ? (diff - deadband) : (diff + deadband)) / (halfRange - deadband);
  return constrain(val, -1.0f, 1.0f);
}

float SbusDriver::normalizeScale(uint16_t raw) {
  float val = ((float)raw - (float)SBUS_MIN) / (float)(SBUS_MAX - SBUS_MIN);
  return constrain(val, 0.0f, 1.0f);
}

void SbusDriver::update(const RobotConfig& cfg, TxCommand& outCmd) {
  uint32_t now = millis();

  // Doc tat ca byte dang co tren UART1
  while (SbusSerial.available()) {
    uint8_t b = (uint8_t)SbusSerial.read();

    // Khoang nghi giua 2 frame SBUS > 3ms -> dong bo lai dau frame 0x0F
    if (_idx > 0 && (now - _lastByteMs) > 4) {
      _idx = 0;
    }
    _lastByteMs = now;

    if (_idx == 0) {
      if (b == 0x0F) {
        _buf[_idx++] = b;
      }
    } else {
      _buf[_idx++] = b;
      if (_idx >= 25) {
        if (parseFrame(_buf)) {
          _lastValidFrameMs = now;
        }
        _idx = 0;
      }
    }
  }

  bool rxAlive = (_lastValidFrameMs > 0) && ((now - _lastValidFrameMs) < FAILSAFE_TIMEOUT_MS);
  bool sbusValid = (cfg.sbusEnabled != 0) && rxAlive && !_failsafe;

  uint8_t chThr = min<uint8_t>(cfg.sbusChThrottle, 15);
  uint8_t chStr = min<uint8_t>(cfg.sbusChSteer, 15);
  uint8_t chSpd = min<uint8_t>(cfg.sbusChSpeed, 15);
  uint8_t chMod = min<uint8_t>(cfg.sbusChMode, 15);

  float scale = sbusValid ? normalizeScale(_channels[chSpd]) : 1.0f;
  uint8_t scalePct = (uint8_t)roundf(scale * 100.0f);

  float thrNorm = sbusValid ? normalizeStick(_channels[chThr]) : 0.0f;
  float strNorm = sbusValid ? normalizeStick(_channels[chStr]) : 0.0f;

  // Chi tinh stickActive cho can di chuyen / re (KHONG tinh kenh ga!)
  bool movingNow = sbusValid && (fabsf(thrNorm) > 0.001f || fabsf(strNorm) > 0.001f);
  if (movingNow) {
    _lastStickActiveMs = now;
  }
  bool overrideHold = sbusValid && (_lastStickActiveMs > 0) &&
                      ((now - _lastStickActiveMs) < HYBRID_RELEASE_MS);

  // Cong tac 3 nac chuyen mode
  uint8_t modeSw = g_robot.controlMode;
  if (sbusValid) {
    uint16_t rawMode = _channels[chMod];
    if (rawMode < 600) {
      modeSw = MODE_PC_AUTO;
    } else if (rawMode < 1400) {
      modeSw = MODE_HYBRID;
    } else {
      modeSw = MODE_TX_MANUAL;
    }
  }

  outCmd.valid = sbusValid;
  outCmd.speedScalePct = scalePct;
  outCmd.modeFromSwitch = modeSw;
  outCmd.stickActive = movingNow || overrideHold;
  // Cach A: kenh ga chi gioi han toc do lenh lai tu TX
  outCmd.vx = thrNorm * cfg.txMaxLinVel * scale;
  outCmd.vyaw = -strNorm * cfg.txMaxAngVel * scale; // Gat phai -> quay phai (vyaw am theo REP-103)

  // Cap nhat telemetry SBUS vao shared state
  portENTER_CRITICAL(&g_robot.stateMux);
  for (int i = 0; i < 16; i++) g_robot.sbus.channels[i] = _channels[i];
  g_robot.sbus.connected = rxAlive;
  g_robot.sbus.failsafe = !sbusValid;
  g_robot.sbus.frameLost = _frameLost;
  g_robot.sbus.speedScalePct = scalePct;
  g_robot.sbus.lastFrameMs = _lastValidFrameMs;
  portEXIT_CRITICAL(&g_robot.stateMux);
}
