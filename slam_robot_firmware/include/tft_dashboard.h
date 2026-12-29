#pragma once

#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include "robot_state.h"

class TftDashboard {
public:
  void begin();
  void showBootMessage(const char* line1, const char* line2 = nullptr);
  void loop();

private:
  void drawStaticLayout();
  void drawHeader(const char* ipText, bool wifiOk, bool apMode, const PowerData& pwr);
  void drawModeAndPower(uint8_t mode, AgentState agentSt, const SbusState& sbus, const PowerData& pwr);
  void drawMotionOdomSensors(const OdomData& odom, const MotorTelemetry& mot,
                             const PowerData& pwr, const ImuData& imu,
                             LidarHealth lidarH, float lidarHz, int lidarPts);
  void drawHealthBox(bool wifiOk, bool apMode, int8_t rssi, const char* ssid,
                     AgentState agentSt, const char* agentIp,
                     LidarHealth lidarH, float lidarHz, int lidarPts,
                     const ImuData& imu,
                     bool encL, bool encR);
  void drawLowBatBanner(const PowerData& pwr, bool invert);
  void drawRadarBox(LidarHealth lidarH, ImuHealth imuH);
  void drawOtaScreen();
  void printLineCached(int16_t x, int16_t y, uint16_t fg, const char* text,
                       char* cache, size_t cacheSize, uint16_t& colCache, uint8_t padLen);

  Adafruit_ST7789 _tft{5, 22, 21}; // CS=5, DC=22, RST=21

  uint32_t _lastUiMs = 0;
  uint32_t _lastAnimMs = 0;
  int _radarAngle = 0;
  bool _blink = false;
  bool _layoutDrawn = false;
  bool _wasOta = false;
  bool _wasLowBat = false;
  int8_t _prevRadarErrorState = -1; // -1=init, 0=ok, 1=missing/err

  // Cache chong nhay (tat ca cac khung)
  uint32_t _prevBatKey = 0xFFFFFFFF;
  uint8_t _prevWifiKey = 255;
  char _prevIp[24] = "";

  uint8_t _prevMode = 255;
  bool _prevModeErr = false;
  bool _prevTxOk = false;
  bool _prevTxOver = false;
  uint8_t _prevGaPct = 255;

  char _prevPwrLine[3][20] = {"", "", ""};
  uint16_t _prevPwrCol[3]  = {0, 0, 0};

  char _prevMotLine1[52] = "";
  uint16_t _prevMotCol1  = 0;
  char _prevMotLine2[52] = "";
  uint16_t _prevMotCol2  = 0;
  char _prevImuParam[30] = "";
  uint16_t _prevImuPCol  = 0;
  char _prevLdrParam[24] = "";
  uint16_t _prevLdrPCol  = 0;

  char _prevHealthLbl[5][10] = {"", "", "", "", ""};
  uint16_t _prevHealthLblCol[5] = {0, 0, 0, 0, 0};
  char _prevHealthLine[5][32] = {"", "", "", "", ""};
  uint16_t _prevHealthCol[5] = {0, 0, 0, 0, 0};
  int8_t _prevEncMask = -1;
};
