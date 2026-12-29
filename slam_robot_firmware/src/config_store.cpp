#include "config_store.h"
#include <Preferences.h>
#include <string.h>

static const char* NVS_NS = "slamcfg";

void ConfigStore::setDefaults(RobotConfig& cfg) {
  memset(&cfg, 0, sizeof(cfg));

  // Mac dinh Wi-Fi / Agent (doi duoc ngay tren Web Server / Captive Portal)
  strlcpy(cfg.wifiSsid, "YOUR_WIFI_SSID", sizeof(cfg.wifiSsid));
  strlcpy(cfg.wifiPass, "YOUR_WIFI_PASSWORD", sizeof(cfg.wifiPass));
  strlcpy(cfg.agentIp, "192.168.1.100", sizeof(cfg.agentIp));
  cfg.agentPort = 8888;

  // Thong so co khi chuan theo ros2_urdf/robot_specs_notes.md
  cfg.ticksPerRev     = 3960.0f;  // JGB37-520: 11 PPR * 4 (Full Quad) * 90
  cfg.wheelRadius     = 0.0325f;  // Duong kinh lop 65.0 mm
  cfg.wheelSeparation = 0.1796f;  // Khoang cach tam 2 banh 179.6 mm
  cfg.maxRpm          = 110.0f;   // 110 RPM khong tai (85 RPM co tai)
  cfg.dirLeft         = -1;
  cfg.dirRight        = -1;
  cfg.encSignLeft     = 1;
  cfg.encSignRight    = -1;

  // Bo PID + Feedforward da tinh chinh cho JGB37-520 110 RPM
  cfg.kp = 1.6f;
  cfg.ki = 5.5f;
  cfg.kd = 0.01f;

  // SBUS mac dinh chua bat (chua co TX -> chay PC SLAM AUTO truoc)
  cfg.sbusEnabled    = 0;
  cfg.sbusChThrottle = 1; // CH2 (0-based)
  cfg.sbusChSteer    = 0; // CH1
  cfg.sbusChSpeed    = 2; // CH3 (kenh ga gioi han toc do TX)
  cfg.sbusChMode     = 4; // CH5 (cong tac 3 nac)
  cfg.txMaxLinVel    = 0.30f; // m/s
  cfg.txMaxAngVel    = 2.00f; // rad/s
}

void ConfigStore::load(RobotConfig& cfg) {
  setDefaults(cfg);

  Preferences prefs;
  if (!prefs.begin(NVS_NS, true)) {
    return;
  }

  String ssid = prefs.getString("ssid", cfg.wifiSsid);
  String pass = prefs.getString("pass", cfg.wifiPass);
  String ip   = prefs.getString("aip",  cfg.agentIp);
  strlcpy(cfg.wifiSsid, ssid.c_str(), sizeof(cfg.wifiSsid));
  strlcpy(cfg.wifiPass, pass.c_str(), sizeof(cfg.wifiPass));
  strlcpy(cfg.agentIp,  ip.c_str(),   sizeof(cfg.agentIp));

  cfg.agentPort       = prefs.getUShort("aport", cfg.agentPort);
  cfg.ticksPerRev     = prefs.getFloat("tpr",   cfg.ticksPerRev);
  cfg.wheelRadius     = prefs.getFloat("wrad",  cfg.wheelRadius);
  cfg.wheelSeparation = prefs.getFloat("wsep",  cfg.wheelSeparation);
  cfg.maxRpm          = prefs.getFloat("mrpm",  cfg.maxRpm);
  cfg.dirLeft         = prefs.getChar("dirL",   cfg.dirLeft);
  cfg.dirRight        = prefs.getChar("dirR",   cfg.dirRight);
  cfg.encSignLeft     = prefs.getChar("encL",   cfg.encSignLeft);
  cfg.encSignRight    = prefs.getChar("encR",   cfg.encSignRight);

  cfg.kp = prefs.getFloat("kp", cfg.kp);
  cfg.ki = prefs.getFloat("ki", cfg.ki);
  cfg.kd = prefs.getFloat("kd", cfg.kd);

  cfg.sbusEnabled    = prefs.getUChar("sbEn",  cfg.sbusEnabled);
  cfg.sbusChThrottle = prefs.getUChar("sbThr", cfg.sbusChThrottle);
  cfg.sbusChSteer    = prefs.getUChar("sbStr", cfg.sbusChSteer);
  cfg.sbusChSpeed    = prefs.getUChar("sbSpd", cfg.sbusChSpeed);
  cfg.sbusChMode     = prefs.getUChar("sbMod", cfg.sbusChMode);
  cfg.txMaxLinVel    = prefs.getFloat("txLin", cfg.txMaxLinVel);
  cfg.txMaxAngVel    = prefs.getFloat("txAng", cfg.txMaxAngVel);

  prefs.end();

  // Bao ve gia tri hop le
  if (cfg.ticksPerRev < 100.0f)     cfg.ticksPerRev = 3960.0f;
  if (cfg.wheelRadius < 0.005f)     cfg.wheelRadius = 0.0325f;
  if (cfg.wheelSeparation < 0.05f)  cfg.wheelSeparation = 0.1796f;
  if (cfg.maxRpm < 10.0f)           cfg.maxRpm = 110.0f;
  if (cfg.dirLeft != -1)            cfg.dirLeft = 1;
  if (cfg.dirRight != -1)           cfg.dirRight = 1;
  if (cfg.encSignLeft != -1)        cfg.encSignLeft = 1;
  if (cfg.encSignRight != -1)       cfg.encSignRight = 1;
}

bool ConfigStore::save(const RobotConfig& cfg) {
  Preferences prefs;
  if (!prefs.begin(NVS_NS, false)) {
    return false;
  }

  prefs.putString("ssid", cfg.wifiSsid);
  prefs.putString("pass", cfg.wifiPass);
  prefs.putString("aip",  cfg.agentIp);
  prefs.putUShort("aport", cfg.agentPort);

  prefs.putFloat("tpr",  cfg.ticksPerRev);
  prefs.putFloat("wrad", cfg.wheelRadius);
  prefs.putFloat("wsep", cfg.wheelSeparation);
  prefs.putFloat("mrpm", cfg.maxRpm);
  prefs.putChar("dirL",  cfg.dirLeft);
  prefs.putChar("dirR",  cfg.dirRight);
  prefs.putChar("encL",  cfg.encSignLeft);
  prefs.putChar("encR",  cfg.encSignRight);

  prefs.putFloat("kp", cfg.kp);
  prefs.putFloat("ki", cfg.ki);
  prefs.putFloat("kd", cfg.kd);

  prefs.putUChar("sbEn",  cfg.sbusEnabled);
  prefs.putUChar("sbThr", cfg.sbusChThrottle);
  prefs.putUChar("sbStr", cfg.sbusChSteer);
  prefs.putUChar("sbSpd", cfg.sbusChSpeed);
  prefs.putUChar("sbMod", cfg.sbusChMode);
  prefs.putFloat("txLin", cfg.txMaxLinVel);
  prefs.putFloat("txAng", cfg.txMaxAngVel);

  prefs.end();
  return true;
}

void ConfigStore::resetFactory(RobotConfig& cfg) {
  Preferences prefs;
  if (prefs.begin(NVS_NS, false)) {
    prefs.clear();
    prefs.end();
  }
  setDefaults(cfg);
  save(cfg);
}
