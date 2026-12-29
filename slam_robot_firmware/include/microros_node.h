#pragma once

#include <Arduino.h>
#include "robot_state.h"
#include "lidar_driver.h"

class MicroRosNode {
public:
  void begin();
  void loop(LidarDriver& lidar, bool forceReconnect = false);

private:
  void configureTransport();
  bool createEntities();
  void destroyEntities();
  void fillStampFromAge(uint32_t sampleMs, int32_t& outSec, uint32_t& outNanosec);
  void fillStampNow(int32_t& outSec, uint32_t& outNanosec);

  void publishScanIfReady(LidarDriver& lidar);
  void publishOdomIfReady();
  void publishImuIfReady();
  void publishBatteryIfDue();
  void publishStatusIfDue();

  bool _entitiesCreated = false;
  uint32_t _lastPingTryMs = 0;
  uint32_t _lastSyncMs = 0;
  uint32_t _lastOdomPubMs = 0;
  uint32_t _lastImuPubMs = 0;
  uint32_t _lastBatPubMs = 0;
  uint32_t _lastStatusPubMs = 0;
  int _pingFailCount = 0;
  int _pubFailCount = 0;
};
