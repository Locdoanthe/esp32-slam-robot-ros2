#include "power_monitor.h"
#include "pins.h"
#include <Wire.h>

bool PowerMonitor::begin() {
  if (xSemaphoreTake(g_robot.i2cMutex, pdMS_TO_TICKS(50)) != pdTRUE) {
    _ok = false;
    return false;
  }
  _ok = _ina.begin(&Wire);
  xSemaphoreGive(g_robot.i2cMutex);

  if (!_ok) {
    Serial.println("[PWR] Khong tim thay INA219 (0x40) tren I2C 27/14");
  } else {
    Serial.println("[PWR] INA219 OK");
  }

  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.power.inaOk = _ok;
  portEXIT_CRITICAL(&g_robot.stateMux);
  return _ok;
}

// Duong cong xa pin 3S 18650 (9.6V..12.6V)
int PowerMonitor::voltageToPercent3S(float v) {
  static const float kV[]   = { 9.6f, 10.2f, 10.8f, 11.1f, 11.4f, 11.7f, 12.0f, 12.6f };
  static const int   kPct[] = {    0,    10,    20,    40,    60,    75,    88,   100 };
  constexpr int N = sizeof(kV) / sizeof(kV[0]);

  if (v <= kV[0]) return 0;
  if (v >= kV[N - 1]) return 100;

  for (int i = 0; i < N - 1; i++) {
    if (v >= kV[i] && v <= kV[i + 1]) {
      float t = (v - kV[i]) / (kV[i + 1] - kV[i]);
      return kPct[i] + (int)roundf(t * (float)(kPct[i + 1] - kPct[i]));
    }
  }
  return 0;
}

void PowerMonitor::update() {
  uint32_t now = millis();
  if (now - _lastSampleMs < POWER_SAMPLE_MS) return;
  _lastSampleMs = now;

  if (!_ok) {
    static uint32_t lastRetry = 0;
    if (now - lastRetry > 3000) {
      lastRetry = now;
      begin();
    }
    return;
  }

  float busV = 0.0f, curMa = 0.0f, pwrMw = 0.0f;
  if (xSemaphoreTake(g_robot.i2cMutex, pdMS_TO_TICKS(20)) != pdTRUE) return;
  busV  = _ina.getBusVoltage_V();
  curMa = _ina.getCurrent_mA();
  pwrMw = _ina.getPower_mW();
  xSemaphoreGive(g_robot.i2cMutex);

  if (busV < 0.0f) busV = 0.0f;
  if (!_filtInit) {
    _voltFilt = busV;
    _filtInit = true;
  } else {
    _voltFilt += 0.25f * (busV - _voltFilt);
  }

  int pct = voltageToPercent3S(_voltFilt);
  bool lowBat = (busV > 2.0f) && (pct <= LOW_BAT_PCT_THRESH || _voltFilt < LOW_BAT_VOLT_THRESH);

  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.power.voltageV = _voltFilt;
  g_robot.power.currentMa = curMa;
  g_robot.power.powerW = pwrMw / 1000.0f;
  g_robot.power.batteryPct = pct;
  g_robot.power.lowBattery = lowBat;
  g_robot.power.inaOk = true;
  portEXIT_CRITICAL(&g_robot.stateMux);
}
