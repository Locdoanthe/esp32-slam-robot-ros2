#include "tft_dashboard.h"
#include "pins.h"
#include <SPI.h>
#include <math.h>
#include <string.h>

// Bang mau RGB565
static constexpr uint16_t C_BG       = 0x0841;
static constexpr uint16_t C_PANEL    = 0x10A2;
static constexpr uint16_t C_BORDER   = 0x2965;
static constexpr uint16_t C_CYAN     = 0x07FF;
static constexpr uint16_t C_GREEN    = 0x07E0;
static constexpr uint16_t C_YELLOW   = 0xFFE0;
static constexpr uint16_t C_RED      = 0xF800;
static constexpr uint16_t C_RED_DARK = 0x3800;
static constexpr uint16_t C_TEXT_DIM = 0x8410;

void TftDashboard::begin() {
  _tft.init(240, 320);
  _tft.invertDisplay(false);
  _tft.setRotation(3);
  _tft.setTextWrap(false);
  showBootMessage("SLAM MICRO-ROS", "Starting...");
}

void TftDashboard::showBootMessage(const char* line1, const char* line2) {
  _layoutDrawn = false;
  _tft.fillScreen(C_BG);
  _tft.drawRoundRect(16, 65, 288, 110, 8, C_CYAN);
  _tft.setTextColor(C_CYAN);
  _tft.setTextSize(2);
  _tft.setCursor(32, 90);
  _tft.print(line1);
  if (line2) {
    _tft.setTextColor(ST77XX_WHITE);
    _tft.setTextSize(1);
    _tft.setCursor(32, 130);
    _tft.print(line2);
  }
}

void TftDashboard::drawStaticLayout() {
  _tft.fillScreen(C_BG);

  // Header bar (0..29)
  _tft.fillRect(0, 0, 320, 29, C_PANEL);
  _tft.drawFastHLine(0, 29, 320, C_CYAN);

  // Panel 1: Mode (trai: 6..203) & Power (phai: 208..313) (y=32..84, h=52)
  _tft.fillRoundRect(6, 32, 198, 52, 5, C_PANEL);
  _tft.drawRoundRect(6, 32, 198, 52, 5, C_BORDER);

  _tft.fillRoundRect(208, 32, 106, 52, 5, C_PANEL);
  _tft.drawRoundRect(208, 32, 106, 52, 5, C_BORDER);

  // Panel 2: Motion + Odom + IMU/LiDAR params (y=87..139, h=52)
  _tft.fillRoundRect(6, 87, 308, 52, 5, C_PANEL);
  _tft.drawRoundRect(6, 87, 308, 52, 5, C_BORDER);

  // Panel 3: Health 5 dong (trai: 6..223) + Radar (phai: 228..313) (y=142..237, h=95)
  _tft.fillRoundRect(6, 142, 218, 95, 5, C_PANEL);
  _tft.drawRoundRect(6, 142, 218, 95, 5, C_BORDER);

  _tft.fillRoundRect(228, 142, 86, 95, 5, C_PANEL);
  _tft.drawRoundRect(228, 142, 86, 95, 5, C_BORDER);

  // Reset tat ca cache de ve moi
  _prevBatKey = 0xFFFFFFFF;
  _prevWifiKey = 255;
  _prevIp[0] = '\0';
  _prevMode = 255;
  for (int i = 0; i < 3; i++) { _prevPwrLine[i][0] = '\0'; _prevPwrCol[i] = 0; }
  _prevMotLine1[0] = '\0'; _prevMotCol1 = 0;
  _prevMotLine2[0] = '\0'; _prevMotCol2 = 0;
  _prevImuParam[0] = '\0'; _prevImuPCol = 0;
  _prevLdrParam[0] = '\0'; _prevLdrPCol = 0;
  for (int i = 0; i < 5; i++) {
    _prevHealthLbl[i][0] = '\0';
    _prevHealthLblCol[i] = 0;
    _prevHealthLine[i][0] = '\0';
    _prevHealthCol[i] = 0;
  }
  _prevEncMask = -1;
  _prevRadarErrorState = -1;
  _layoutDrawn = true;
}

void TftDashboard::printLineCached(int16_t x, int16_t y, uint16_t fg, const char* text,
                                   char* cache, size_t cacheSize, uint16_t& colCache, uint8_t padLen) {
  char padded[54];
  size_t n = strlen(text);
  if (padLen >= sizeof(padded)) padLen = sizeof(padded) - 1;
  for (uint8_t i = 0; i < padLen; i++) {
    padded[i] = (i < n) ? text[i] : ' ';
  }
  padded[padLen] = '\0';

  if (fg == colCache && strcmp(padded, cache) == 0) return;
  strlcpy(cache, padded, cacheSize);
  colCache = fg;

  _tft.setTextSize(1);
  _tft.setTextColor(fg, C_PANEL); // Ve de nen C_PANEL truc tiep -> KHONG nhay man hinh
  _tft.setCursor(x, y);
  _tft.print(padded);
}

// ================= HEADER: WIFI/IP + BATTERY =================
void TftDashboard::drawHeader(const char* ipText, bool wifiOk, bool apMode, const PowerData& pwr) {
  uint8_t wKey = (wifiOk ? 2 : (apMode ? 1 : 0));
  if (wKey != _prevWifiKey || strcmp(ipText, _prevIp) != 0) {
    _prevWifiKey = wKey;
    strlcpy(_prevIp, ipText, sizeof(_prevIp));
    _tft.fillRect(4, 2, 196, 25, C_PANEL);
    _tft.setTextSize(1);
    _tft.setCursor(8, 4);

    if (wifiOk) {
      _tft.setTextColor(C_CYAN);
      _tft.print("SLAM MICRO-ROS");
      _tft.setCursor(8, 16);
      _tft.setTextColor(ST77XX_WHITE);
      _tft.print("IP: ");
      _tft.print(ipText);
    } else if (apMode) {
      _tft.setTextColor(C_YELLOW);
      _tft.print("AP: " AP_SETUP_SSID);
      _tft.setCursor(8, 16);
      _tft.setTextColor(ST77XX_WHITE);
      _tft.print("Setup: 192.168.4.1");
    } else {
      // Khong co Wi-Fi -> DO + !
      _tft.setTextColor(C_RED);
      _tft.print("!WIFI NOT CONNECTED!");
      _tft.setCursor(8, 16);
      _tft.print("!IP: NO NETWORK [!]");
    }
  }

  bool noIna = !pwr.inaOk;
  bool no12V = pwr.inaOk && (pwr.voltageV < 5.0f);
  int pct = constrain(pwr.batteryPct, 0, 100);
  uint32_t bKey = ((uint32_t)noIna << 18) | ((uint32_t)no12V << 17) |
                  ((uint32_t)(pwr.lowBattery ? 1 : 0) << 16) | (uint32_t)pct;

  if (bKey != _prevBatKey) {
    _prevBatKey = bKey;
    _tft.fillRect(202, 2, 116, 25, C_PANEL);

    if (noIna || no12V) {
      // Khong tim thay INA219 hoac chua bat pin 12V -> DO + !
      _tft.setTextColor(C_RED);
      _tft.setTextSize(2);
      _tft.setCursor(204, 7);
      _tft.print(noIna ? "!INA" : "!12V");

      _tft.drawRect(262, 6, 46, 18, C_RED);
      _tft.fillRect(308, 11, 4, 8, C_RED);
      _tft.setTextSize(1);
      _tft.setCursor(271, 11);
      _tft.print(noIna ? "!ERR" : "!OFF");
    } else {
      uint16_t col = pwr.lowBattery ? C_RED : ((pct <= 40) ? C_YELLOW : C_GREEN);
      uint16_t boxCol = pwr.lowBattery ? C_RED : ST77XX_WHITE;

      _tft.setTextColor(col);
      _tft.setTextSize(2);
      _tft.setCursor(204, 7);
      if (pwr.lowBattery) {
        _tft.printf("!%2d%%", min(pct, 99));
      } else {
        _tft.printf("%3d%%", pct);
      }

      _tft.drawRect(262, 6, 46, 18, boxCol);
      _tft.fillRect(308, 11, 4, 8, boxCol);
      int bars = (pct > 75) ? 4 : (pct > 50) ? 3 : (pct > 25) ? 2 : (pct > 5) ? 1 : 0;
      for (int i = 0; i < bars; i++) {
        _tft.fillRect(265 + i * 10, 9, 8, 12, col);
      }
    }
  }
}

// ================= PANEL 1: MODE / TX & POWER INA219 =================
void TftDashboard::drawModeAndPower(uint8_t mode, AgentState agentSt, const SbusState& sbus, const PowerData& pwr) {
  bool txOk = sbus.connected && !sbus.failsafe;
  bool agentOk = (agentSt == AGENT_CONNECTED);

  // Kiem tra nguon dieu khien cua mode hien tai co dang bi thieu khong
  bool modeMissingInput = false;
  if (mode == MODE_PC_AUTO && !agentOk) modeMissingInput = true;
  else if (mode == MODE_HYBRID && !agentOk && !txOk) modeMissingInput = true;
  else if (mode == MODE_TX_MANUAL && !txOk) modeMissingInput = true;

  if (mode != _prevMode || modeMissingInput != _prevModeErr ||
      txOk != _prevTxOk || sbus.txOverriding != _prevTxOver || sbus.speedScalePct != _prevGaPct) {
    _prevMode = mode;
    _prevModeErr = modeMissingInput;
    _prevTxOk = txOk;
    _prevTxOver = sbus.txOverriding;
    _prevGaPct = sbus.speedScalePct;

    _tft.fillRect(10, 35, 190, 46, C_PANEL);
    _tft.setTextSize(2);
    _tft.setCursor(11, 37);

    if (mode == MODE_PC_AUTO) {
      if (agentOk) {
        _tft.setTextColor(C_CYAN);
        _tft.print("PC SLAM AUTO");
      } else {
        _tft.setTextColor(C_RED);
        _tft.print("!AUTO(NO PC!)");
      }
    } else if (mode == MODE_HYBRID) {
      if (agentOk || txOk) {
        _tft.setTextColor(C_YELLOW);
        _tft.print("HYBRID PC+TX");
      } else {
        _tft.setTextColor(C_RED);
        _tft.print("!HYBRID(NONE)");
      }
    } else {
      if (txOk) {
        _tft.setTextColor(ST77XX_WHITE);
        _tft.print("TX MANUAL");
      } else {
        _tft.setTextColor(C_RED);
        _tft.print("!MANUAL(NORX)");
      }
    }

    // Badge TX + Thong so GA% cua TX
    _tft.setTextSize(1);
    if (!txOk) {
      // Chua cam / mat mach thu RX SBUS -> DO + ! cho ca TX va GA
      _tft.fillRoundRect(11, 60, 96, 18, 3, C_RED_DARK);
      _tft.drawRoundRect(11, 60, 96, 18, 3, C_RED);
      _tft.setTextColor(C_RED);
      _tft.setCursor(17, 65);
      _tft.print("!TX: NO RX!");

      _tft.setCursor(113, 65);
      _tft.print("!GA:---%[!]");
    } else {
      uint16_t badgeBg = C_BORDER;
      uint16_t badgeFg = ST77XX_WHITE;
      const char* badgeTxt = "TX: LOCKED";
      if (mode != MODE_PC_AUTO && sbus.txOverriding) {
        badgeBg = C_YELLOW; badgeFg = C_BG; badgeTxt = "TX: OVERRIDE";
      } else if (mode != MODE_PC_AUTO) {
        badgeBg = C_GREEN; badgeFg = C_BG; badgeTxt = "TX: ACTIVE";
      }

      _tft.fillRoundRect(11, 60, 96, 18, 3, badgeBg);
      _tft.setTextColor(badgeFg);
      _tft.setCursor(17, 65);
      _tft.print(badgeTxt);

      _tft.setTextColor(mode == MODE_PC_AUTO ? C_TEXT_DIM : C_GREEN);
      _tft.setCursor(113, 65);
      _tft.printf("GA: %3u%%", (unsigned)sbus.speedScalePct);
    }
  }

  // Khung Nguon ben phai (INA219: BAT / CUR / PWR)
  char pLines[3][20];
  uint16_t pCols[3];

  if (!pwr.inaOk) {
    // Khong tim thay INA219 -> tat ca thong so nguon chuyen DO + !
    strlcpy(pLines[0], "!BAT: --.--V!", sizeof(pLines[0]));
    strlcpy(pLines[1], "!CUR: --.--A!", sizeof(pLines[1]));
    strlcpy(pLines[2], "!PWR: NO INA!", sizeof(pLines[2]));
    pCols[0] = pCols[1] = pCols[2] = C_RED;
  } else if (pwr.voltageV < 5.0f) {
    // Chua bat cong tac pin 12V -> tat ca thong so nguon chuyen DO + !
    snprintf(pLines[0], sizeof(pLines[0]), "!BAT:%5.2f V!", pwr.voltageV);
    strlcpy(pLines[1], "!CUR: NO 12V!", sizeof(pLines[1]));
    strlcpy(pLines[2], "!PWR:  0.0 W!", sizeof(pLines[2]));
    pCols[0] = pCols[1] = pCols[2] = C_RED;
  } else if (pwr.lowBattery) {
    // Pin yeu <= 15% -> DO + !
    snprintf(pLines[0], sizeof(pLines[0]), "!BAT:%5.2f V!", pwr.voltageV);
    snprintf(pLines[1], sizeof(pLines[1]), "!CUR:%5.2f A!", pwr.currentMa / 1000.0f);
    snprintf(pLines[2], sizeof(pLines[2]), "!PWR:%5.1f W!", pwr.powerW);
    pCols[0] = pCols[1] = pCols[2] = C_RED;
  } else {
    snprintf(pLines[0], sizeof(pLines[0]), "BAT: %5.2f V", pwr.voltageV);
    snprintf(pLines[1], sizeof(pLines[1]), "CUR: %5.2f A", pwr.currentMa / 1000.0f);
    snprintf(pLines[2], sizeof(pLines[2]), "PWR: %5.1f W", pwr.powerW);
    pCols[0] = C_CYAN;
    pCols[1] = ST77XX_WHITE;
    pCols[2] = C_TEXT_DIM;
  }

  const int16_t pys[3] = {37, 53, 69};
  for (int i = 0; i < 3; i++) {
    printLineCached(214, pys[i], pCols[i], pLines[i], _prevPwrLine[i], sizeof(_prevPwrLine[i]), _prevPwrCol[i], 14);
  }
}

// ================= PANEL 2: VELOCITY, ODOM, IMU & LIDAR PARAMS =================
void TftDashboard::drawMotionOdomSensors(const OdomData& odom, const MotorTelemetry& mot,
                                         const PowerData& pwr, const ImuData& imu,
                                         LidarHealth lidarH, float lidarHz, int lidarPts) {
  char line1[52], line2[52], imuStr[30], ldrStr[24];
  uint16_t col1, col2, imuCol, ldrCol;

  bool encErr = (!mot.encLeftOk || !mot.encRightOk);
  bool no12V  = (!pwr.inaOk || pwr.voltageV < 5.0f);

  // 1) Toc do dai V, toc do goc W, RPM banh L/R (phu thuoc Encoder & nguon 12V motor)
  if (encErr) {
    char rL[8], rR[8];
    if (mot.encLeftOk)  snprintf(rL, sizeof(rL), "%+4.0f", mot.rpmL);
    else                strlcpy(rL, "!ERR", sizeof(rL));
    if (mot.encRightOk) snprintf(rR, sizeof(rR), "%+4.0f", mot.rpmR);
    else                strlcpy(rR, "!ERR", sizeof(rR));

    snprintf(line1, sizeof(line1), "!V:%+5.2fm/s !W:%+5.2fr/s !RPM:%s/%s [!ENC]",
             odom.vx, odom.vyaw, rL, rR);
    col1 = C_RED;
  } else if (no12V) {
    snprintf(line1, sizeof(line1), "!V:%+5.2fm/s !W:%+5.2fr/s !RPM:NO 12V POWER!",
             odom.vx, odom.vyaw);
    col1 = C_RED;
  } else {
    snprintf(line1, sizeof(line1), "V:%+5.2fm/s  W:%+5.2fr/s  RPM:%+4.0f/%+4.0f",
             odom.vx, odom.vyaw, mot.rpmL, mot.rpmR);
    col1 = ST77XX_WHITE;
  }

  // 2) Toa do Odom X, Y, YAW (phu thuoc Encoder)
  if (encErr) {
    snprintf(line2, sizeof(line2), "!X:%+5.2fm !Y:%+5.2fm !YAW:%+5.1fd [!ENC ERR]",
             odom.x, odom.y, odom.theta * 180.0 / M_PI);
    col2 = C_RED;
  } else {
    snprintf(line2, sizeof(line2), "X:%+6.2fm  Y:%+6.2fm  YAW:%+6.1fdeg",
             odom.x, odom.y, odom.theta * 180.0 / M_PI);
    col2 = C_CYAN;
  }

  // 3a) Thong so IMU (GZ toc do goc gyro & AZ gia toc) -> khong lap IMU thi chuyen DO + !
  if (imu.health == IMU_OK) {
    snprintf(imuStr, sizeof(imuStr), "IMU GZ:%+5.2f AZ:%+5.1f", imu.gz, imu.az);
    imuCol = C_GREEN;
  } else if (imu.health == IMU_CALIBRATING) {
    strlcpy(imuStr, "IMU: CALIBRATING GYRO...", sizeof(imuStr));
    imuCol = C_YELLOW;
  } else {
    strlcpy(imuStr, "!IMU GZ:--.-- AZ:--.- [!]", sizeof(imuStr));
    imuCol = C_RED;
  }

  // 3b) Thong so LiDAR (so diem & tan so) -> khong cam/tat LiDAR thi chuyen DO + !
  if (lidarH == LIDAR_OK) {
    snprintf(ldrStr, sizeof(ldrStr), "LDR:%3dp %4.1fHz", min(lidarPts, 999), lidarHz);
    ldrCol = C_GREEN;
  } else {
    strlcpy(ldrStr, "!LDR:--p --.-Hz[!]", sizeof(ldrStr));
    ldrCol = C_RED;
  }

  printLineCached(12,  91, col1,   line1,  _prevMotLine1, sizeof(_prevMotLine1), _prevMotCol1, 48);
  printLineCached(12, 107, col2,   line2,  _prevMotLine2, sizeof(_prevMotLine2), _prevMotCol2, 48);
  printLineCached(12, 123, imuCol, imuStr, _prevImuParam, sizeof(_prevImuParam), _prevImuPCol, 27);
  printLineCached(182, 123, ldrCol, ldrStr, _prevLdrParam, sizeof(_prevLdrParam), _prevLdrPCol, 19);
}

// ================= PANEL 3 LEFT: 5-LINE DIAGNOSTIC HEALTH =================
void TftDashboard::drawHealthBox(bool wifiOk, bool apMode, int8_t rssi, const char* ssid,
                                 AgentState agentSt, const char* agentIp,
                                 LidarHealth lidarH, float lidarHz, int lidarPts,
                                 const ImuData& imu,
                                 bool encL, bool encR) {
  const int16_t ys[5] = {148, 165, 182, 199, 216};
  char lbls[4][10];
  uint16_t lblCols[4];
  char vals[4][32];
  uint16_t cols[4];

  // 1. WIFI
  if (wifiOk) {
    strlcpy(lbls[0], "WIFI : ", sizeof(lbls[0]));
    lblCols[0] = ST77XX_WHITE;
    char shortSsid[14];
    strlcpy(shortSsid, ssid, sizeof(shortSsid));
    snprintf(vals[0], sizeof(vals[0]), "%ddBm %s", (int)rssi, shortSsid);
    cols[0] = C_GREEN;
  } else if (apMode) {
    strlcpy(lbls[0], "!WIFI: ", sizeof(lbls[0]));
    lblCols[0] = C_YELLOW;
    strlcpy(vals[0], "AP SETUP (192.168.4.1)", sizeof(vals[0]));
    cols[0] = C_YELLOW;
  } else {
    strlcpy(lbls[0], "!WIFI: ", sizeof(lbls[0]));
    lblCols[0] = C_RED;
    strlcpy(vals[0], "!DISCONNECTED [!]", sizeof(vals[0]));
    cols[0] = C_RED;
  }

  // 2. AGENT (micro-ROS PC)
  if (agentSt == AGENT_CONNECTED) {
    strlcpy(lbls[1], "AGENT: ", sizeof(lbls[1]));
    lblCols[1] = ST77XX_WHITE;
    strlcpy(vals[1], g_robot.rosStreamOk ? "OK | TX ACTIVE" : "OK | IDLE", sizeof(vals[1]));
    cols[1] = g_robot.rosStreamOk ? C_CYAN : C_GREEN;
  } else if (agentSt == AGENT_STANDBY) {
    strlcpy(lbls[1], "!AGNT: ", sizeof(lbls[1]));
    lblCols[1] = C_RED;
    strlcpy(vals[1], "!NO PC (STANDBY) [!]", sizeof(vals[1]));
    cols[1] = C_RED;
  } else {
    strlcpy(lbls[1], "!AGNT: ", sizeof(lbls[1]));
    lblCols[1] = C_RED;
    snprintf(vals[1], sizeof(vals[1]), "!NO PC %s", agentIp);
    cols[1] = C_RED;
  }

  // 3. LIDAR
  if (lidarH == LIDAR_OK) {
    strlcpy(lbls[2], "LIDAR: ", sizeof(lbls[2]));
    lblCols[2] = ST77XX_WHITE;
    snprintf(vals[2], sizeof(vals[2]), "OK (%.1fHz %dp)", lidarHz, min(lidarPts, 999));
    cols[2] = C_GREEN;
  } else if (lidarH == LIDAR_OFF) {
    strlcpy(lbls[2], "!LIDR: ", sizeof(lbls[2]));
    lblCols[2] = C_RED;
    strlcpy(vals[2], "!STOPPED (OFF) [!]", sizeof(vals[2]));
    cols[2] = C_RED;
  } else if (lidarH == LIDAR_BAD_DATA) {
    strlcpy(lbls[2], "!LIDR: ", sizeof(lbls[2]));
    lblCols[2] = C_RED;
    strlcpy(vals[2], "!BAD DATA / LOW 5V!", sizeof(vals[2]));
    cols[2] = C_RED;
  } else {
    strlcpy(lbls[2], "!LIDR: ", sizeof(lbls[2]));
    lblCols[2] = C_RED;
    strlcpy(vals[2], "!NOT FOUND (0B) [!]", sizeof(vals[2]));
    cols[2] = C_RED;
  }

  // 4. IMU
  if (imu.health == IMU_OK) {
    strlcpy(lbls[3], "IMU  : ", sizeof(lbls[3]));
    lblCols[3] = ST77XX_WHITE;
    snprintf(vals[3], sizeof(vals[3]), "OK (%.0fHz 0x%02X)", imu.hz, imu.whoAmI);
    cols[3] = C_GREEN;
  } else if (imu.health == IMU_CALIBRATING) {
    strlcpy(lbls[3], "IMU  : ", sizeof(lbls[3]));
    lblCols[3] = C_YELLOW;
    strlcpy(vals[3], "CALIBRATING...", sizeof(vals[3]));
    cols[3] = C_YELLOW;
  } else {
    strlcpy(lbls[3], "!IMU : ", sizeof(lbls[3]));
    lblCols[3] = C_RED;
    strlcpy(vals[3], "!NOT FOUND (I2C) [!]", sizeof(vals[3]));
    cols[3] = C_RED;
  }

  for (int i = 0; i < 4; i++) {
    printLineCached(12,      ys[i], lblCols[i], lbls[i], _prevHealthLbl[i],  sizeof(_prevHealthLbl[i]),  _prevHealthLblCol[i], 7);
    printLineCached(12 + 42, ys[i], cols[i],    vals[i], _prevHealthLine[i], sizeof(_prevHealthLine[i]), _prevHealthCol[i],    26);
  }

  // 5. ENCODER (to mau tung banh doc lap de biet chinh xac banh nao mat encoder!)
  int8_t encMask = (encL ? 1 : 0) | (encR ? 2 : 0);
  if (encMask != _prevEncMask) {
    _prevEncMask = encMask;
    bool bothOk = (encL && encR);
    _tft.setTextSize(1);
    _tft.setTextColor(bothOk ? ST77XX_WHITE : C_RED, C_PANEL);
    _tft.setCursor(12, ys[4]);
    _tft.print(bothOk ? "ENC  : " : "!ENC : ");

    _tft.setTextColor(encL ? C_GREEN : C_RED, C_PANEL);
    _tft.print(encL ? "L:OK     " : "!L:ERR!  ");

    _tft.setTextColor(encR ? C_GREEN : C_RED, C_PANEL);
    _tft.print(encR ? "R:OK     " : "!R:ERR!  ");
  }
}

void TftDashboard::drawLowBatBanner(const PowerData& pwr, bool invert) {
  uint16_t bg = invert ? C_RED : C_PANEL;
  uint16_t fg = invert ? ST77XX_WHITE : C_RED;
  _tft.fillRoundRect(6, 142, 218, 95, 5, bg);
  _tft.drawRoundRect(6, 142, 218, 95, 5, C_RED);

  _tft.setTextColor(fg);
  _tft.setTextSize(2);
  _tft.setCursor(18, 156);
  _tft.print("! LOW BATTERY !");

  _tft.setTextSize(1);
  _tft.setCursor(24, 186);
  _tft.printf("!3S PACK: %d%% (%.2f V)!", pwr.batteryPct, pwr.voltageV);
  _tft.setCursor(24, 204);
  _tft.print("!WARNING - RECHARGE SOON!");
}

// ================= PANEL 3 RIGHT: LIDAR RADAR =================
void TftDashboard::drawRadarBox(LidarHealth lidarH, ImuHealth imuH) {
  int cx = 271, cy = 189, r = 31;

  if (lidarH != LIDAR_OK) {
    // LiDAR khong tim thay / tat / loi -> Vong radar DO + chu !NO LIDAR!
    if (_prevRadarErrorState != 1) {
      _prevRadarErrorState = 1;
      _tft.fillRoundRect(230, 144, 82, 91, 4, C_PANEL);
      _tft.drawCircle(cx, cy, 33, C_RED);
      _tft.drawCircle(cx, cy, 19, C_RED_DARK);
      _tft.drawFastHLine(cx - 33, cy, 66, C_RED_DARK);
      _tft.drawFastVLine(cx, cy - 33, 66, C_RED_DARK);

      _tft.fillRoundRect(235, 180, 72, 18, 3, C_RED_DARK);
      _tft.drawRoundRect(235, 180, 72, 18, 3, C_RED);
      _tft.setTextSize(1);
      _tft.setTextColor(C_RED);
      _tft.setCursor(241, 185);
      _tft.print("!NO LIDAR!");
    }
    return;
  }

  // Khi LiDAR phuc hoi OK tro lai -> ve lai khung radar sach se 1 lan
  if (_prevRadarErrorState != 0) {
    _prevRadarErrorState = 0;
    _tft.fillRoundRect(230, 144, 82, 91, 4, C_PANEL);
    _tft.drawCircle(cx, cy, 33, C_BORDER);
  }

  float oldRad = _radarAngle * 0.0174533f;
  _tft.drawLine(cx, cy, cx + (int)(cosf(oldRad) * r), cy + (int)(sinf(oldRad) * r), C_PANEL);

  _tft.drawCircle(cx, cy, 19, C_BORDER);
  _tft.drawCircle(cx, cy, 7,  C_BORDER);
  _tft.drawFastHLine(cx - 32, cy, 64, C_BORDER);
  _tft.drawFastVLine(cx, cy - 32, 64, C_BORDER);

  _radarAngle = (_radarAngle + 18) % 360;
  float newRad = _radarAngle * 0.0174533f;
  uint16_t sweepColor = (imuH == IMU_OK) ? C_GREEN : C_CYAN;
  _tft.drawLine(cx, cy, cx + (int)(cosf(newRad) * r), cy + (int)(sinf(newRad) * r), sweepColor);
}

void TftDashboard::drawOtaScreen() {
  showBootMessage("WEB OTA UPDATE", "Motor braked. Do not power off...");
}

void TftDashboard::loop() {
  if (g_robot.otaModeActive) {
    if (!_wasOta) {
      _wasOta = true;
      drawOtaScreen();
    }
    return;
  }
  if (_wasOta || !_layoutDrawn) {
    _wasOta = false;
    drawStaticLayout();
  }

  uint32_t now = millis();

  // Animation / trang thai Radar ~10Hz
  if (now - _lastAnimMs >= 100) {
    _lastAnimMs = now;
    drawRadarBox(g_robot.lidarHealth, g_robot.imu.health);
  }

  // Cap nhat thong so 4Hz (250ms)
  if (now - _lastUiMs < 250) return;
  _lastUiMs = now;

  PowerData pwr;
  OdomData odom;
  ImuData imu;
  MotorTelemetry mot;
  SbusState sbus;
  bool wifiOk, apMode;
  int8_t rssi;
  char ipBuf[24];
  AgentState agentSt;
  LidarHealth lidarH;
  float lidarHz;
  int lidarPts;

  portENTER_CRITICAL(&g_robot.stateMux);
  pwr = g_robot.power;
  odom = g_robot.odom;
  imu = g_robot.imu;
  mot = g_robot.motor;
  sbus = g_robot.sbus;
  wifiOk = g_robot.wifiConnected;
  apMode = g_robot.apModeActive;
  rssi = g_robot.wifiRssi;
  strlcpy(ipBuf, g_robot.ipStr, sizeof(ipBuf));
  agentSt = g_robot.agentState;
  lidarH = g_robot.lidarHealth;
  lidarHz = g_robot.lidarHz;
  lidarPts = g_robot.lidarValidPts;
  portEXIT_CRITICAL(&g_robot.stateMux);

  char ssid[64], agentIp[32];
  xSemaphoreTake(g_robot.cfgMutex, portMAX_DELAY);
  strlcpy(ssid, g_robot.cfg.wifiSsid, sizeof(ssid));
  strlcpy(agentIp, g_robot.cfg.agentIp, sizeof(agentIp));
  xSemaphoreGive(g_robot.cfgMutex);

  drawHeader(ipBuf, wifiOk, apMode, pwr);
  drawModeAndPower(g_robot.controlMode, agentSt, sbus, pwr);
  drawMotionOdomSensors(odom, mot, pwr, imu, lidarH, lidarHz, lidarPts);

  if (pwr.lowBattery) {
    _wasLowBat = true;
    for (int i = 0; i < 4; i++) {
      _prevHealthLbl[i][0] = '\0';
      _prevHealthLine[i][0] = '\0';
    }
    _prevEncMask = -1;
    _blink = !_blink;
    drawLowBatBanner(pwr, _blink);
  } else {
    if (_wasLowBat) {
      _wasLowBat = false;
      _tft.fillRoundRect(6, 142, 218, 95, 5, C_PANEL);
      _tft.drawRoundRect(6, 142, 218, 95, 5, C_BORDER);
    }
    drawHealthBox(wifiOk, apMode, rssi, ssid, agentSt, agentIp,
                  lidarH, lidarHz, lidarPts, imu, mot.encLeftOk, mot.encRightOk);
  }
}
