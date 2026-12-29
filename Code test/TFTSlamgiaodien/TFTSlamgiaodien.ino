#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>

// ================= CẤU HÌNH CHÂN MÀN HÌNH =================
#define TFT_CS    5
#define TFT_RST   21
#define TFT_DC    22
// MOSI = 23, SCLK = 18

Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

// ================= BẢNG MÀU TÙY CHỈNH (RGB565) =================
#define C_BG        0x0841  // Xanh đen đậm
#define C_PANEL     0x10A2  // Xám xanh tối
#define C_BORDER    0x2965  // Viền khung
#define C_CYAN      0x07FF  // Xanh ngọc
#define C_GREEN     0x07E0  // Xanh lá OK
#define C_YELLOW    0xFFE0  // Vàng cảnh báo
#define C_RED       0xF800  // Đỏ lỗi / mất kết nối
#define C_TEXT_DIM  0x8410  // Chữ xám phụ

// ================= BIẾN DỮ LIỆU HỆ THỐNG =================
// 1. Thông số Pin
int   batteryPercent = 85;        // 0 -> 100 (%)
float batteryVoltage = 20.4;      // Điện áp thực tế (V)
const int LOW_BAT_THRESHOLD = 15; // Ngưỡng cảnh báo pin yếu (%)

// 2. Chế độ điều khiển: 1 = PC SLAM (Khóa TX), 2 = HYBRID, 3 = MANUAL
int controlMode = 1;

// 3. Trạng thái Wi-Fi & micro-ROS Agent
bool   wifiConnected     = true;
String wifiName          = "YOUR_WIFI_SSID";
bool   microRosConnected = true;
bool   rosStreamOk       = true;  // True khi rcl_publish các topic thành công

// 4. Trạng thái YDLIDAR X2 (GPIO 4)
// 0 = NO SIGNAL (0B), 1 = BAD DATA / LOW 5V, 2 = OK
int   lidarTxStatus = 2;
float lidarHz       = 7.2;

// 5. Trạng thái MPU6050 (I2C: SDA=27, SCL=14)
// 0 = I2C ERR (Mất ACK / lỗi dây), 1 = CALIBRATING, 2 = OK
int   imuStatus = 2;
float imuHz     = 50.0;

// 6. Trạng thái Encoder 2 bánh (JGB37-520)
// true = OK, false = FAULT (Quay ngược chiều hoặc đứt dây không nhảy xung khi cấp PWM)
bool encLeftOk  = true;
bool encRightOk = true;

// ================= BIẾN LƯU TRẠNG THÁI CŨ (CHỐNG NHÁY MÀN) =================
int    prevBat           = -1;
float  prevVolt          = -1.0;
int    prevMode          = -1;
bool   prevWifiState     = false;
String prevWifiName      = "";
bool   prevRosState      = false;
bool   prevStreamOk      = false;
int    prevLidarTxStatus = -1;
float  prevLidarHz       = -1.0;
int    prevImuStatus     = -1;
float  prevImuHz         = -1.0;
bool   prevEncLeftOk     = true;
bool   prevEncRightOk    = true;

unsigned long lastAnimTime = 0;
int radarAngle = 0;
bool blinkState = false;

void drawStaticLayout();
void updateDashboard(bool force);
void drawBatteryWidget(int pct);
void drawPackVoltage(float volt);
void drawControlModeBox(int mode);
void drawTelemetryBox();
void drawLowBatteryAlert(bool state);
void drawLidarRadarAnim();

void setup() {
  Serial.begin(115200);

  tft.init(240, 320);
  tft.invertDisplay(false);
  tft.setRotation(1);

  drawStaticLayout();
  updateDashboard(true);
}

void loop() {
  // -----------------------------------------------------------------
  // [KHU VỰC TEST GIẢ LẬP - XÓA KHI GHÉP VÀO CODE MICRO-ROS CHÍNH]
  static unsigned long simTimer = 0;
  static int simStep = 0;
  if (millis() - simTimer > 2500) {
    simTimer = millis();
    simStep = (simStep + 1) % 4;

    if (simStep == 0) {
      // Kịch bản 1: Toàn bộ hệ thống hoạt động chuẩn
      wifiConnected = true; wifiName = "YOUR_WIFI_SSID";
      microRosConnected = true; rosStreamOk = true;
      lidarTxStatus = 2; lidarHz = 7.2;
      imuStatus = 2; imuHz = 50.0;
      encLeftOk = true; encRightOk = true;
      batteryPercent = 85; batteryVoltage = 20.4; controlMode = 1;
    } else if (simStep == 1) {
      // Kịch bản 2: Lỗi MPU6050 (Mất ACK I2C) & Chế độ Hybrid
      wifiConnected = true;
      microRosConnected = true; rosStreamOk = true;
      lidarTxStatus = 2; lidarHz = 7.1;
      imuStatus = 0; imuHz = 0.0;
      encLeftOk = true; encRightOk = true;
      controlMode = 2;
    } else if (simStep == 2) {
      // Kịch bản 3: Lỗi dây TX LiDAR & Lỗi Encoder bánh phải
      wifiConnected = true;
      microRosConnected = true; rosStreamOk = false;
      lidarTxStatus = 0; lidarHz = 0.0;
      imuStatus = 2; imuHz = 49.8;
      encLeftOk = true; encRightOk = false;
      controlMode = 3;
    } else {
      // Kịch bản 4: Mất Wi-Fi & Cảnh báo pin yếu
      wifiConnected = false;
      microRosConnected = false; rosStreamOk = false;
      lidarTxStatus = 1; lidarHz = 0.0;
      imuStatus = 0;
      encLeftOk = false; encRightOk = false;
      batteryPercent = 12; batteryVoltage = 16.2;
    }
  }
  // -----------------------------------------------------------------

  updateDashboard(false);

  if (millis() - lastAnimTime > 80) {
    lastAnimTime = millis();
    drawLidarRadarAnim();

    if (batteryPercent <= LOW_BAT_THRESHOLD) {
      blinkState = !blinkState;
      drawLowBatteryAlert(blinkState);
    }
  }
}

// ================= HÀM VẼ KHUNG TĨNH (CHỈ CHẠY 1 LẦN) =================
void drawStaticLayout() {
  tft.fillScreen(C_BG);

  // Header Bar
  tft.fillRect(0, 0, 320, 36, C_PANEL);
  tft.drawFastHLine(0, 36, 320, C_CYAN);

  tft.setTextColor(C_CYAN);
  tft.setTextSize(2);
  tft.setCursor(10, 10);
  tft.print("SLAM MICRO-ROS");

  // Khung Mode điều khiển (Giữa màn hình)
  tft.fillRoundRect(10, 44, 300, 74, 6, C_PANEL);
  tft.drawRoundRect(10, 44, 300, 74, 6, C_BORDER);
  tft.setTextColor(C_TEXT_DIM);
  tft.setTextSize(1);
  tft.setCursor(20, 52);
  tft.print("CONTROL ARCHITECTURE");

  // Khung Trạng thái kết nối & Cảm biến bên trái
  tft.fillRoundRect(10, 126, 205, 104, 6, C_PANEL);
  tft.drawRoundRect(10, 126, 205, 104, 6, C_BORDER);

  // Khung Radar LiDAR bên phải
  tft.fillRoundRect(222, 126, 88, 104, 6, C_PANEL);
  tft.drawRoundRect(222, 126, 88, 104, 6, C_BORDER);
  tft.drawCircle(266, 178, 34, C_BORDER);
  tft.drawCircle(266, 178, 20, C_BORDER);
  tft.drawCircle(266, 178, 7,  C_BORDER);
  tft.drawFastHLine(228, 178, 76, C_BORDER);
  tft.drawFastVLine(266, 140, 76, C_BORDER);
}

// ================= HÀM CẬP NHẬT DỮ LIỆU ĐỘNG =================
void updateDashboard(bool force) {
  int clampedBat = constrain(batteryPercent, 0, 100);

  // 1. Cập nhật Pin (%)
  if (force || clampedBat != prevBat) {
    bool wasLow = (prevBat != -1 && prevBat <= LOW_BAT_THRESHOLD);
    prevBat = clampedBat;
    drawBatteryWidget(clampedBat);

    if (clampedBat > LOW_BAT_THRESHOLD && wasLow) {
      force = true;
    }
  }

  // 2. Cập nhật điện áp Pack Pin ở góc phải khung Control
  if (force || abs(batteryVoltage - prevVolt) >= 0.1) {
    prevVolt = batteryVoltage;
    drawPackVoltage(batteryVoltage);
  }

  // 3. Cập nhật Chế độ điều khiển
  if (force || controlMode != prevMode) {
    prevMode = controlMode;
    drawControlModeBox(controlMode);
  }

  // 4. Cập nhật bảng chẩn đoán Wi-Fi, Agent, LiDAR, MPU6050 & Encoder
  bool telemetryChanged = (wifiConnected != prevWifiState) ||
                          (wifiName != prevWifiName) ||
                          (microRosConnected != prevRosState) ||
                          (rosStreamOk != prevStreamOk) ||
                          (lidarTxStatus != prevLidarTxStatus) ||
                          (abs(lidarHz - prevLidarHz) >= 0.2) ||
                          (imuStatus != prevImuStatus) ||
                          (abs(imuHz - prevImuHz) >= 1.0) ||
                          (encLeftOk != prevEncLeftOk) ||
                          (encRightOk != prevEncRightOk);

  if (force || telemetryChanged) {
    prevWifiState     = wifiConnected;
    prevWifiName      = wifiName;
    prevRosState      = microRosConnected;
    prevStreamOk      = rosStreamOk;
    prevLidarTxStatus = lidarTxStatus;
    prevLidarHz       = lidarHz;
    prevImuStatus     = imuStatus;
    prevImuHz         = imuHz;
    prevEncLeftOk     = encLeftOk;
    prevEncRightOk    = encRightOk;

    if (clampedBat > LOW_BAT_THRESHOLD) {
      drawTelemetryBox();
    }
  }
}

// ================= VẼ ICON PIN 4 VẠCH + SỐ % =================
void drawBatteryWidget(int pct) {
  tft.fillRect(195, 4, 122, 28, C_PANEL);

  uint16_t batColor = C_GREEN;
  if (pct <= LOW_BAT_THRESHOLD) batColor = C_RED;
  else if (pct <= 40) batColor = C_YELLOW;

  tft.setTextColor(batColor);
  tft.setTextSize(2);
  tft.setCursor(200, 10);
  if (pct < 100) tft.print(" ");
  if (pct < 10)  tft.print(" ");
  tft.print(pct);
  tft.print("%");

  tft.drawRect(256, 8, 48, 20, ST77XX_WHITE);
  tft.fillRect(304, 13, 4, 10, ST77XX_WHITE);

  int bars = 0;
  if (pct > 75) bars = 4;
  else if (pct > 50) bars = 3;
  else if (pct > 25) bars = 2;
  else if (pct > 5)  bars = 1;

  for (int i = 0; i < bars; i++) {
    tft.fillRect(260 + (i * 11), 11, 8, 14, batColor);
  }
}

// ================= VẼ ĐIỆN ÁP PACK PIN (GÓC PHẢI KHUNG GIỮA) =================
void drawPackVoltage(float volt) {
  tft.fillRect(225, 49, 78, 12, C_PANEL);
  tft.setTextSize(1);
  tft.setCursor(228, 52);
  tft.setTextColor(C_TEXT_DIM);
  tft.print("BAT:");
  tft.setTextColor(C_CYAN);
  tft.print(volt, 1);
  tft.print("V");
}

// ================= VẼ KHUNG CHẾ ĐỘ ĐIỀU KHIỂN =================
void drawControlModeBox(int mode) {
  tft.fillRect(15, 64, 290, 48, C_PANEL);

  if (mode == 1) {
    tft.setTextColor(C_CYAN);
    tft.setTextSize(2);
    tft.setCursor(20, 68);
    tft.print("MODE: PC SLAM AUTO");

    tft.fillRoundRect(20, 91, 155, 18, 4, C_RED);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(1);
    tft.setCursor(32, 96);
    tft.print("TX REMOTE: LOCKED");

    tft.setTextColor(C_TEXT_DIM);
    tft.setCursor(185, 96);
    tft.print("CMD_VEL: ROS2");
  } 
  else if (mode == 2) {
    tft.setTextColor(C_YELLOW);
    tft.setTextSize(2);
    tft.setCursor(20, 68);
    tft.print("MODE: HYBRID PC+TX");

    tft.fillRoundRect(20, 91, 155, 18, 4, C_GREEN);
    tft.setTextColor(C_BG);
    tft.setTextSize(1);
    tft.setCursor(32, 96);
    tft.print("TX REMOTE: ACTIVE");

    tft.setTextColor(C_TEXT_DIM);
    tft.setCursor(185, 96);
    tft.print("OVERRIDE: ON");
  } 
  else {
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(2);
    tft.setCursor(20, 68);
    tft.print("MODE: TX MANUAL");

    tft.fillRoundRect(20, 91, 155, 18, 4, C_BORDER);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(1);
    tft.setCursor(32, 96);
    tft.print("PC SLAM: STANDBY");
  }
}

// ================= VẼ KHUNG CHẨN ĐOÁN KẾT NỐI & CẢM BIẾN (5 DÒNG) =================
void drawTelemetryBox() {
  tft.fillRoundRect(10, 126, 205, 104, 6, C_PANEL);
  tft.drawRoundRect(10, 126, 205, 104, 6, C_BORDER);

  tft.setTextColor(C_TEXT_DIM);
  tft.setTextSize(1);
  tft.setCursor(18, 132);
  tft.print("LINK & SENSOR HEALTH");

  // --- DÒNG 1: WI-FI ---
  tft.setCursor(18, 147);
  tft.setTextColor(ST77XX_WHITE);
  tft.print("WIFI : ");
  if (wifiConnected) {
    tft.setTextColor(C_GREEN);
    String shortSsid = wifiName;
    if (shortSsid.length() > 14) {
      shortSsid = shortSsid.substring(0, 13) + "..";
    }
    tft.print("OK [");
    tft.print(shortSsid);
    tft.print("]");
  } else {
    tft.setTextColor(C_RED);
    tft.print("DISCONNECTED");
  }

  // --- DÒNG 2: MICRO-ROS AGENT ---
  tft.setCursor(18, 163);
  tft.setTextColor(ST77XX_WHITE);
  tft.print("AGENT: ");
  if (!wifiConnected) {
    tft.setTextColor(C_TEXT_DIM);
    tft.print("NO NETWORK");
  } else if (!microRosConnected) {
    tft.setTextColor(C_RED);
    tft.print("WAITING PC...");
  } else {
    tft.setTextColor(C_GREEN);
    tft.print("OK | ");
    if (rosStreamOk) {
      tft.setTextColor(C_CYAN);
      tft.print("TX ACTIVE");
    } else {
      tft.setTextColor(C_YELLOW);
      tft.print("TX STALLED");
    }
  }

  // --- DÒNG 3: YDLIDAR X2 (GPIO 4) ---
  tft.setCursor(18, 179);
  tft.setTextColor(ST77XX_WHITE);
  tft.print("LIDAR: ");
  if (lidarTxStatus == 2) {
    tft.setTextColor(C_GREEN);
    tft.print("OK (");
    tft.print(lidarHz, 1);
    tft.print("Hz)");
  } else if (lidarTxStatus == 1) {
    tft.setTextColor(C_YELLOW);
    tft.print("BAD DATA / LOW 5V");
  } else {
    tft.setTextColor(C_RED);
    tft.print("NO SIGNAL (0B)");
  }

  // --- DÒNG 4: MPU6050 / MPU6500 (I2C) ---
  tft.setCursor(18, 195);
  tft.setTextColor(ST77XX_WHITE);
  tft.print("IMU  : ");
  if (imuStatus == 2) {
    tft.setTextColor(C_GREEN);
    tft.print("OK (");
    tft.print((int)imuHz);
    tft.print("Hz)");
  } else if (imuStatus == 1) {
    tft.setTextColor(C_YELLOW);
    tft.print("CALIBRATING...");
  } else {
    tft.setTextColor(C_RED);
    tft.print("I2C ERR (NO ACK)");
  }

  // --- DÒNG 5: ENCODER BÁNH TRÁI & BÁNH PHẢI ---
  tft.setCursor(18, 211);
  tft.setTextColor(ST77XX_WHITE);
  tft.print("ENC  : ");

  tft.setTextColor(encLeftOk ? C_GREEN : C_RED);
  tft.print(encLeftOk ? "L:OK  " : "L:ERR ");

  tft.setTextColor(encRightOk ? C_GREEN : C_RED);
  tft.print(encRightOk ? "R:OK" : "R:ERR");
}

// ================= VẼ CẢNH BÁO PIN SẮP HẾT =================
void drawLowBatteryAlert(bool state) {
  uint16_t bg = state ? C_RED : C_PANEL;
  uint16_t fg = state ? ST77XX_WHITE : C_RED;

  tft.fillRoundRect(10, 126, 205, 104, 6, bg);
  tft.drawRoundRect(10, 126, 205, 104, 6, C_RED);

  tft.setTextColor(fg);
  tft.setTextSize(2);
  tft.setCursor(22, 146);
  tft.print("! LOW BATTERY !");

  tft.setTextSize(1);
  tft.setCursor(22, 178);
  tft.print("CAPACITY: ");
  tft.print(batteryPercent);
  tft.print("% (");
  tft.print(batteryVoltage, 1);
  tft.print("V)");

  tft.setCursor(22, 198);
  tft.print("STOP SLAM & RECHARGE");
}

// ================= HIỆU ỨNG RADAR LIDAR =================
void drawLidarRadarAnim() {
  int cx = 266, cy = 178, r = 32;
  
  float oldRad = radarAngle * 0.0174533;
  tft.drawLine(cx, cy, cx + cos(oldRad) * r, cy + sin(oldRad) * r, C_PANEL);

  tft.drawCircle(cx, cy, 20, C_BORDER);
  tft.drawCircle(cx, cy, 7,  C_BORDER);

  // Đổi tia quét sang đỏ nếu LiDAR hoặc IMU gặp lỗi nghiêm trọng
  uint16_t sweepColor = (lidarTxStatus == 2 && imuStatus == 2) ? C_GREEN : C_RED;

  radarAngle = (radarAngle + 15) % 360;
  float newRad = radarAngle * 0.0174533;
  tft.drawLine(cx, cy, cx + cos(newRad) * r, cy + sin(newRad) * r, sweepColor);
}