#include <Arduino.h>
#include <Wire.h>
#include "pins.h"
#include "config_store.h"
#include "robot_state.h"
#include "sbus_driver.h"
#include "motor_odom.h"
#include "imu_driver.h"
#include "power_monitor.h"
#include "lidar_driver.h"
#include "web_portal.h"
#include "microros_node.h"
#include "tft_dashboard.h"

RobotSharedState g_robot;

static SbusDriver          s_sbus;
static MotorOdomController s_motorOdom;
static ImuDriver           s_imu;
static PowerMonitor        s_power;
static LidarDriver         s_lidar;
static WebPortal           s_web;
static MicroRosNode        s_microRos;
static TftDashboard        s_tft;

// ================= CORE 1: REAL-TIME CONTROL TASK =================
// Chay doc lap hoan toan voi Wi-Fi / micro-ROS / TFT de khong bao gio bi tre PID/SBUS
static void controlTask(void*) {
  uint32_t lastImuUs = micros();
  uint32_t lastCtrlUs = micros();
  TxCommand txCmd;

  for (;;) {
    uint32_t nowUs = micros();

    // 1. Lay mau IMU 200 Hz (5 ms)
    if ((uint32_t)(nowUs - lastImuUs) >= IMU_SAMPLE_PERIOD_US) {
      if ((uint32_t)(nowUs - lastImuUs) > 5 * IMU_SAMPLE_PERIOD_US) lastImuUs = nowUs;
      else lastImuUs += IMU_SAMPLE_PERIOD_US;
      s_imu.sample();
    }

    // 2. Doc cau hinh snapshot
    RobotConfig cfg;
    xSemaphoreTake(g_robot.cfgMutex, portMAX_DELAY);
    cfg = g_robot.cfg;
    xSemaphoreGive(g_robot.cfgMutex);

    // 3. Doc khung SBUS (UART1 GPIO16)
    s_sbus.update(cfg, txCmd);

    // 4. Vong dieu khien PID + Odometry 50 Hz (20 ms)
    uint32_t ctrlElapsedUs = (uint32_t)(nowUs - lastCtrlUs);
    if (ctrlElapsedUs >= (CONTROL_PERIOD_MS * 1000UL)) {
      float dt = constrain((float)ctrlElapsedUs * 1e-6f, 0.005f, 0.20f);
      lastCtrlUs = nowUs;
      s_motorOdom.step(dt, cfg, txCmd);
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// ================= SERIAL COMMANDS (TEST MOTOR/PID & DEBUG) =================
static uint32_t s_lastPidLogMs = 0;

static void logPidIfTesting() {
  bool active = false;
  MotorTelemetry m;
  portENTER_CRITICAL(&g_robot.stateMux);
  active = g_robot.serialTestActive;
  m = g_robot.motor;
  portEXIT_CRITICAL(&g_robot.stateMux);

  if (!active) return;
  uint32_t now = millis();
  if (now - s_lastPidLogMs >= 50) { // 20 Hz step-response log
    s_lastPidLogMs = now;
    Serial.printf("PID t=%lu L:%.1f,%.1f,%d,%d R:%.1f,%.1f,%d,%d\n",
                  (unsigned long)now,
                  m.targetRpmL, m.rpmL, m.pwmL, m.encLeftOk ? 1 : 0,
                  m.targetRpmR, m.rpmR, m.pwmR, m.encRightOk ? 1 : 0);
  }
}

static void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  if (line.startsWith("run ") || line.startsWith("RUN ")) {
    float rpmL = 0.0f, rpmR = 0.0f;
    unsigned long durMs = 2500;
    int n = sscanf(line.c_str() + 4, "%f %f %lu", &rpmL, &rpmR, &durMs);
    if (n >= 1) {
      if (n == 1) rpmR = rpmL;
      durMs = constrain(durMs, 200UL, 8000UL);
      portENTER_CRITICAL(&g_robot.stateMux);
      g_robot.serialTestRpmL = rpmL;
      g_robot.serialTestRpmR = rpmR;
      g_robot.serialTestUntilMs = millis() + (uint32_t)durMs;
      g_robot.serialTestActive = true;
      portEXIT_CRITICAL(&g_robot.stateMux);
      Serial.printf("[TEST] Run L=%.1f R=%.1f RPM trong %lu ms\n", rpmL, rpmR, durMs);
    }
  } else if (line.equalsIgnoreCase("stop") || line.equalsIgnoreCase("s")) {
    portENTER_CRITICAL(&g_robot.stateMux);
    g_robot.serialTestActive = false;
    g_robot.serialTestRpmL = 0.0f;
    g_robot.serialTestRpmR = 0.0f;
    portEXIT_CRITICAL(&g_robot.stateMux);
    Serial.println("[TEST] STOP");
  } else if (line.startsWith("pid ") || line.startsWith("PID ")) {
    float kp = 0, ki = 0, kd = 0;
    if (sscanf(line.c_str() + 4, "%f %f %f", &kp, &ki, &kd) == 3) {
      xSemaphoreTake(g_robot.cfgMutex, portMAX_DELAY);
      g_robot.cfg.kp = max(0.0f, kp);
      g_robot.cfg.ki = max(0.0f, ki);
      g_robot.cfg.kd = max(0.0f, kd);
      ConfigStore::save(g_robot.cfg);
      xSemaphoreGive(g_robot.cfgMutex);
      Serial.printf("[PID] Saved Kp=%.3f Ki=%.3f Kd=%.4f\n", kp, ki, kd);
    }
  } else if (line.startsWith("dir ") || line.startsWith("DIR ")) {
    int dL = 1, dR = 1, eL = 1, eR = 1;
    if (sscanf(line.c_str() + 4, "%d %d %d %d", &dL, &dR, &eL, &eR) == 4) {
      xSemaphoreTake(g_robot.cfgMutex, portMAX_DELAY);
      g_robot.cfg.dirLeft      = (dL < 0) ? -1 : 1;
      g_robot.cfg.dirRight     = (dR < 0) ? -1 : 1;
      g_robot.cfg.encSignLeft  = (eL < 0) ? -1 : 1;
      g_robot.cfg.encSignRight = (eR < 0) ? -1 : 1;
      ConfigStore::save(g_robot.cfg);
      xSemaphoreGive(g_robot.cfgMutex);
      Serial.printf("[DIR] Saved dirL=%d dirR=%d encL=%d encR=%d\n", dL, dR, eL, eR);
    }
  } else if (line.equalsIgnoreCase("ticks")) {
    int64_t tL, tR;
    portENTER_CRITICAL(&g_robot.stateMux);
    tL = g_robot.rawTicksL;
    tR = g_robot.rawTicksR;
    portEXIT_CRITICAL(&g_robot.stateMux);
    Serial.printf("[TICKS] L=%lld R=%lld\n", (long long)tL, (long long)tR);
  } else if (line.equalsIgnoreCase("status")) {
    Serial.printf("[STATUS] IP=%s | AP=%d | Mode=%u | Agent=%u | Bat=%.2fV (%d%%) | LiDAR=%.1fHz | IMU=%.0fHz | PID=(%.2f,%.2f,%.3f) | DIR=(%d,%d,%d,%d) | Odom=(%.2f,%.2f,%.1fdeg)\n",
                  g_robot.ipStr, g_robot.apModeActive ? 1 : 0, (unsigned)g_robot.controlMode,
                  (unsigned)g_robot.agentState, g_robot.power.voltageV, g_robot.power.batteryPct,
                  g_robot.lidarHz, g_robot.imu.hz,
                  g_robot.cfg.kp, g_robot.cfg.ki, g_robot.cfg.kd,
                  (int)g_robot.cfg.dirLeft, (int)g_robot.cfg.dirRight,
                  (int)g_robot.cfg.encSignLeft, (int)g_robot.cfg.encSignRight,
                  g_robot.odom.x, g_robot.odom.y, g_robot.odom.theta * 180.0 / M_PI);
  } else if (line.equalsIgnoreCase("resetcfg")) {
    xSemaphoreTake(g_robot.cfgMutex, portMAX_DELAY);
    ConfigStore::resetFactory(g_robot.cfg);
    xSemaphoreGive(g_robot.cfgMutex);
    Serial.println("[CFG] Da khoi phuc mac dinh -> khoi dong lai...");
    delay(300);
    ESP.restart();
  } else if (line.equalsIgnoreCase("reboot")) {
    ESP.restart();
  } else {
    Serial.println("Lenh: run <L> <R> [ms] | stop | pid <kp> <ki> <kd> | dir <dL> <dR> <eL> <eR> | ticks | status | resetcfg | reboot");
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  delay(300);
  Serial.println("\n=== XESLAM ROBOT ESP32 FIRMWARE ===");

  g_robot.i2cMutex = xSemaphoreCreateMutex();
  g_robot.cfgMutex = xSemaphoreCreateMutex();

  // 1. Doc cau hinh tu NVS Flash
  ConfigStore::load(g_robot.cfg);
  g_robot.controlMode = MODE_PC_AUTO; // Mac dinh PC AUTO khi chua co TX

  // 2. Khoi tao TFT som de hien trang thai khoi dong
  s_tft.begin();
  s_tft.showBootMessage("XESLAM ESP32", "Init Motor & Calib IMU...");

  // 3. Motor phanh dung yen + Encoder + SBUS
  s_motorOdom.begin();
  s_sbus.begin();

  // 4. Bus I2C chung (SDA=27, SCL=14) cho INA219 + MPU6500
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(5); // 5ms max timeout de day I2C long khong bao gio treo task PID
  s_power.begin();
  if (s_imu.begin()) {
    s_imu.calibrateGyroBlocking(300);
  }

  // 5. LiDAR + Wi-Fi/Web/CaptivePortal + micro-ROS
  s_lidar.begin();
  s_tft.showBootMessage("XESLAM ESP32", "Connecting Wi-Fi...");
  s_web.begin();
  s_microRos.begin();

  // 6. Chay task dieu khien thoi gian thuc tren Core 1
  xTaskCreatePinnedToCore(controlTask, "ctrl_core1", 6144, NULL, 3, NULL, 1);
  Serial.println("[INIT] San sang! Core 1: PID/Odom/IMU/SBUS | Core 0: WiFi/Web/ROS/LiDAR/TFT");
}

void loop() {
  handleSerial();
  logPidIfTesting();
  s_web.loop();
  s_lidar.loop();
  s_power.update();
  s_microRos.loop(s_lidar, s_web.consumeConfigNetworkChanged());
  s_tft.loop();
  delay(1);
}
