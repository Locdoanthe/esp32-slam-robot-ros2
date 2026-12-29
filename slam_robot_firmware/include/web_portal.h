#pragma once

#include <Arduino.h>
#include <WebServer.h>
#include <DNSServer.h>
#include "robot_state.h"

class WebPortal {
public:
  void begin();
  void loop();
  bool consumeConfigNetworkChanged();

private:
  void startStaConnect();
  void startCaptiveAp();
  void stopCaptiveAp();
  void setupRoutes();

  void handleRoot();
  void handleApiStatus();
  void handleApiLidarMini();
  void handleApiI2cScan();
  void handleApiScanWifi();
  void handleSaveWifi();
  void handleSaveMotion();
  void handleSaveSbus();
  void handleQuickAction();
  void handleDrive();
  void handleOtaUpload();
  void handleOtaFinish();
  void handleCaptiveRedirect();

  WebServer _server{80};
  DNSServer _dns;

  bool _apRunning = false;
  bool _mdnsStarted = false;
  bool _staConnecting = false;
  uint32_t _staStartMs = 0;
  uint32_t _lastStaRetryMs = 0;
  uint32_t _lastNetCheckMs = 0;
  bool _netConfigChanged = false;
  bool _rebootPending = false;
  uint32_t _rebootAtMs = 0;
};
