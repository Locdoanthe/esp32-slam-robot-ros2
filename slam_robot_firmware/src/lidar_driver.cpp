#include "lidar_driver.h"
#include "pins.h"
#include <math.h>
#include <string.h>

static HardwareSerial LidarSerial(2);
LidarDriver* LidarDriver::_instance = nullptr;

static constexpr int MIN_TOTAL_SAMPLES_RING = 180; // chong chia doi vong khi CT_RING_START / nhieu
static constexpr int MIN_TOTAL_SAMPLES_WRAP = 300; // fallback khi mat goi CT_RING_START

void LidarDriver::clearBuffer() {
  for (int i = 0; i < SCAN_POINTS; i++) _workRanges[i] = INFINITY;
}

void LidarDriver::onScanPoint(float angleDeg, float distMm, float quality, bool scanCompleted) {
  (void)quality;
  if (_instance) _instance->handlePoint(angleDeg, distMm, scanCompleted);
}

void LidarDriver::onMotorPin(float value, LDS::lds_pin_t lidarPin) {
  // Mach Slam robot ros2.pdf dieu khien motor X2 qua MOSFET Q1 (GPIO17) va LIDAR_EN (GPIO13);
  // trang thai bat/tat duoc quan ly truc tiep trong setEnabled() de tranh xung dot logic LDS.
  (void)value;
  (void)lidarPin;
}

int LidarDriver::onSerialRead() {
  int c = LidarSerial.read();
  if (c >= 0 && _instance) {
    _instance->_lastByteMs = millis();
    g_robot.lidarRxBytes++;
  }
  return c;
}

void LidarDriver::handlePoint(float angleDeg, float distMm, bool scanCompleted) {
  bool wrapped = (angleDeg < _lastAngle) && ((_lastAngle - angleDeg) > 180.0f);
  _lastAngle = angleDeg;

  // Tinh du 1 vong theo tong so tia (ke ca phong rong it vat can!), uu tien co CT_RING_START
  bool endOfRev = (scanCompleted && _totalSamplesRev >= MIN_TOTAL_SAMPLES_RING) ||
                  (wrapped && _totalSamplesRev >= MIN_TOTAL_SAMPLES_WRAP);

  if (endOfRev) {
    uint32_t now = millis();
    if (_lastScanDoneMs > 0) {
      float d = (float)(now - _lastScanDoneMs) / 1000.0f;
      if (d > 0.05f && d < 1.0f) _lastScanDurationSec = d;
    }
    _lastScanDoneMs = now;

    if (!_scanReady) {
      memcpy(_readyRanges, _workRanges, sizeof(_readyRanges));
      _scanReady = true;
    }

    // Cap nhat ban sao 72 tia (moi 5 do) cho Radar 2D tren Web UI
    uint16_t mini[72];
    for (int i = 0; i < 72; i++) {
      float best = INFINITY;
      for (int k = 0; k < 5; k++) {
        float r = _workRanges[i * 5 + k];
        if (isfinite(r) && r < best) best = r;
      }
      mini[i] = isfinite(best) ? (uint16_t)min(800.0f, best * 100.0f) : 0;
    }
    portENTER_CRITICAL(&g_robot.stateMux);
    g_robot.lidarValidPts = _revPoints;
    memcpy(g_robot.lidarMiniCm, mini, sizeof(mini));
    portEXIT_CRITICAL(&g_robot.stateMux);

    _scansInWindow++;
    clearBuffer();
    _revPoints = 0;
    _totalSamplesRev = 0;
  }

  _totalSamplesRev++;
  int index = (int)(angleDeg + 0.5f) % SCAN_POINTS;
  if (index < 0) index += SCAN_POINTS;
  // YDLIDAR X2 quay CW -> lat sang CCW chuan ROS 2
  index = (SCAN_POINTS - index) % SCAN_POINTS;

  float distM = distMm / 1000.0f;
  if (distM >= 0.12f && distM <= 8.0f) {
    // Neu co >=2 tia cung roi vao 1 o 1 do, giu tia gan hon de tranh bo sot vat can mong
    if (distM < _workRanges[index]) {
      _workRanges[index] = distM;
    }
    _revPoints++;
    _pointsInWindow++;
  }
}

void LidarDriver::begin() {
  _instance = this;
  pinMode(PIN_LIDAR_PWM, OUTPUT);
  pinMode(PIN_LIDAR_EN, OUTPUT);
  digitalWrite(PIN_LIDAR_PWM, LOW);
  digitalWrite(PIN_LIDAR_EN, LOW);

  // Buffer RX lon de khong rot byte khi Wi-Fi / TFT ban
  LidarSerial.setRxBufferSize(4096);
  LidarSerial.begin(115200, SERIAL_8N1, PIN_LIDAR_RX, -1);

  _lidar.setScanPointCallback(onScanPoint);
  _lidar.setMotorPinCallback(onMotorPin);
  _lidar.setSerialReadCallback(onSerialRead);
  _lidar.init();
  clearBuffer();
  _lastStatsMs = millis();
}

void LidarDriver::setEnabled(bool enabled) {
  if (enabled == _motorOn) return;
  _motorOn = enabled;

  if (enabled) {
    while (LidarSerial.available()) LidarSerial.read();
    clearBuffer();
    _revPoints = 0;
    _totalSamplesRev = 0;
    _scanReady = false;
    digitalWrite(PIN_LIDAR_EN, HIGH);
    digitalWrite(PIN_LIDAR_PWM, HIGH);
    _lidar.start();
  } else {
    _lidar.stop();
    digitalWrite(PIN_LIDAR_PWM, LOW);
    digitalWrite(PIN_LIDAR_EN, LOW);
    _scanReady = false;
    portENTER_CRITICAL(&g_robot.stateMux);
    g_robot.lidarHealth = LIDAR_OFF;
    g_robot.lidarHz = 0.0f;
    portEXIT_CRITICAL(&g_robot.stateMux);
  }
}

void LidarDriver::loop() {
  bool shouldRun = g_robot.lidarEnabled && !g_robot.otaModeActive;
  setEnabled(shouldRun);

  if (!_motorOn) return;

  _lidar.loop();

  uint32_t now = millis();
  if (now - _lastStatsMs >= 2000) {
    float elapsedSec = (float)(now - _lastStatsMs) / 1000.0f;
    float hz = (float)_scansInWindow / elapsedSec;

    LidarHealth h = LIDAR_NO_SIGNAL;
    if (_scansInWindow > 0) {
      h = LIDAR_OK;
    } else if (_lastByteMs > 0 && (now - _lastByteMs) < 1500) {
      h = LIDAR_BAD_DATA; // Co byte UART nhung khong du vong quet (thuong do sut ap 5V)
    }

    portENTER_CRITICAL(&g_robot.stateMux);
    g_robot.lidarHealth = h;
    g_robot.lidarHz = hz;
    portEXIT_CRITICAL(&g_robot.stateMux);

    _scansInWindow = 0;
    _pointsInWindow = 0;
    _lastStatsMs = now;
  }
}

bool LidarDriver::consumeScan(float* outRanges360, float& outScanTimeSec) {
  if (!_scanReady) return false;
  memcpy(outRanges360, _readyRanges, sizeof(_readyRanges));
  outScanTimeSec = _lastScanDurationSec;
  _scanReady = false;
  return true;
}
