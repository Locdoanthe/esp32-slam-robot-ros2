#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "config_store.h"

enum ControlMode : uint8_t {
  MODE_PC_AUTO   = 1,
  MODE_HYBRID    = 2,
  MODE_TX_MANUAL = 3
};

enum AgentState : uint8_t {
  AGENT_OFFLINE = 0,
  AGENT_WAITING = 1,
  AGENT_CONNECTED = 2,
  AGENT_STANDBY = 3,
  AGENT_OTA_PAUSED = 4
};

enum LidarHealth : uint8_t {
  LIDAR_OFF       = 0,
  LIDAR_NO_SIGNAL = 1,
  LIDAR_BAD_DATA  = 2,
  LIDAR_OK        = 3
};

enum ImuHealth : uint8_t {
  IMU_ERR         = 0,
  IMU_CALIBRATING = 1,
  IMU_OK          = 2
};

struct OdomData {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  float vx = 0.0f;
  float vyaw = 0.0f;
  uint32_t sampleMs = 0;
  bool fresh = false;
};

struct ImuData {
  float ax = 0.0f, ay = 0.0f, az = 0.0f; // m/s^2 (raw chip frame)
  float gx = 0.0f, gy = 0.0f, gz = 0.0f; // rad/s (raw chip frame, gyro bias removed)
  uint32_t sampleMs = 0;
  bool fresh = false;
  ImuHealth health = IMU_CALIBRATING;
  float hz = 0.0f;
  uint8_t i2cAddr = 0;
  uint8_t whoAmI = 0;
};

struct PowerData {
  float voltageV = 0.0f;
  float currentMa = 0.0f;
  float powerW = 0.0f;
  int batteryPct = 0;
  bool lowBattery = false;
  bool inaOk = false;
};

struct MotorTelemetry {
  float targetRpmL = 0.0f;
  float targetRpmR = 0.0f;
  float rpmL = 0.0f;
  float rpmR = 0.0f;
  int pwmL = 0;
  int pwmR = 0;
  bool encLeftOk = true;
  bool encRightOk = true;
};

struct SbusState {
  uint16_t channels[16] = {0};
  bool connected = false;
  bool failsafe = true;
  bool frameLost = false;
  bool txOverriding = false;
  uint8_t speedScalePct = 100; // 0..100% tu kenh ga
  uint32_t lastFrameMs = 0;
};

struct RobotSharedState {
  // Mutex bao ve config va I2C bus dung chung (MPU6500 + INA219)
  SemaphoreHandle_t i2cMutex = nullptr;
  SemaphoreHandle_t cfgMutex = nullptr;
  portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

  RobotConfig cfg;

  // Mode & commands
  volatile uint8_t controlMode = MODE_PC_AUTO;
  volatile bool lidarEnabled = true;
  volatile bool resetOdomReq = false;
  volatile bool calibImuReq = false;
  volatile bool otaModeActive = false;

  // ROS /cmd_vel & Web Teleop command
  float cmdVelVx = 0.0f;
  float cmdVelVyaw = 0.0f;
  uint32_t lastCmdVelMs = 0;
  uint32_t lastWebDriveMs = 0;

  // Serial PID test override (co timeout tu dong phanh dung)
  bool serialTestActive = false;
  float serialTestRpmL = 0.0f;
  float serialTestRpmR = 0.0f;
  uint32_t serialTestUntilMs = 0;
  int64_t rawTicksL = 0;
  int64_t rawTicksR = 0;

  // Network & Agent
  bool wifiConnected = false;
  bool apModeActive = false;
  int8_t wifiRssi = 0;
  char ipStr[24] = "0.0.0.0";
  AgentState agentState = AGENT_OFFLINE;
  bool rosStreamOk = false;

  // Sensors & telemetry
  OdomData odom;
  ImuData imu;
  PowerData power;
  MotorTelemetry motor;
  SbusState sbus;

  LidarHealth lidarHealth = LIDAR_OFF;
  float lidarHz = 0.0f;
  int lidarValidPts = 0;
  uint32_t lidarRxBytes = 0;
  uint16_t lidarMiniCm[72] = {0}; // 72 tia (moi 5 deg) de ve radar 2D tren Web
};

extern RobotSharedState g_robot;
