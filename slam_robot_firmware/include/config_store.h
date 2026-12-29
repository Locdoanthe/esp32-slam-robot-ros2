#pragma once

#include <Arduino.h>

struct RobotConfig {
  // Wi-Fi & micro-ROS Agent
  char wifiSsid[64];
  char wifiPass[64];
  char agentIp[32];
  uint16_t agentPort;

  // Mechanics (default tu ros2_urdf/robot_specs_notes.md)
  float ticksPerRev;     // 3960.0 (11 PPR * 4 * 90)
  float wheelRadius;     // 0.0325 m (D = 65mm)
  float wheelSeparation; // 0.1796 m
  float maxRpm;          // 110.0 RPM (JGB37-520 12V 110RPM)
  int8_t dirLeft;        // +1 or -1
  int8_t dirRight;       // +1 or -1
  int8_t encSignLeft;    // +1 or -1
  int8_t encSignRight;   // +1 or -1

  // PID (mac dinh cho JGB37-520 110 RPM + xe ~1.3kg)
  float kp;
  float ki;
  float kd;

  // SBUS channel mapping (0-based: 0..15, se dien khi co TX)
  uint8_t sbusEnabled;     // 0 = chua dung TX (mac dinh), 1 = bat doc SBUS
  uint8_t sbusChThrottle;  // Kenh tien/lui (default CH2 -> index 1)
  uint8_t sbusChSteer;     // Kenh re trai/phai (default CH1 -> index 0)
  uint8_t sbusChSpeed;     // Kenh ga chinh toc do toi da (default CH3 -> index 2)
  uint8_t sbusChMode;      // Cong tac 3 nac chuyen mode (default CH5 -> index 4)
  float txMaxLinVel;       // Toc do thang max khi lai TX (m/s)
  float txMaxAngVel;       // Toc do quay max khi lai TX (rad/s)
};

class ConfigStore {
public:
  static void setDefaults(RobotConfig& cfg);
  static void load(RobotConfig& cfg);
  static bool save(const RobotConfig& cfg);
  static void resetFactory(RobotConfig& cfg);
};
