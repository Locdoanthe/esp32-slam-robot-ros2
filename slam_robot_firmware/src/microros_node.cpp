#include "microros_node.h"
#include "pins.h"
#include <math.h>
#include <string.h>

#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <sensor_msgs/msg/laser_scan.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/battery_state.h>
#include <nav_msgs/msg/odometry.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/u_int8.h>
#include <std_msgs/msg/string.h>

// Custom UDP locator (khong dung set_microros_wifi_transports vi no block WiFi.begin)
static struct micro_ros_agent_locator s_locator;

// micro-ROS core handles
static rcl_allocator_t s_allocator;
static rclc_support_t s_support;
static rcl_node_t s_node;
static rclc_executor_t s_executor;

// 5 Publishers (gioi han precompiled = 10)
static rcl_publisher_t s_pubScan;
static rcl_publisher_t s_pubOdom;
static rcl_publisher_t s_pubImu;
static rcl_publisher_t s_pubBattery;
static rcl_publisher_t s_pubStatus;

// 5 Subscriptions (gioi han precompiled = 5)
static rcl_subscription_t s_subCmdVel;
static rcl_subscription_t s_subLidarEn;
static rcl_subscription_t s_subResetOdom;
static rcl_subscription_t s_subSetMode;
static rcl_subscription_t s_subOtaEn;

// Static message buffers (tranh malloc/leak khi reconnect nhieu lan)
static sensor_msgs__msg__LaserScan s_scanMsg;
static float s_scanRanges[LidarDriver::SCAN_POINTS];
static char s_laserFrame[] = "laser_frame";

static nav_msgs__msg__Odometry s_odomMsg;
static char s_odomFrame[] = "odom";
static char s_baseFootprintFrame[] = "base_footprint";

static sensor_msgs__msg__Imu s_imuMsg;
static char s_imuFrame[] = "imu_link";

static sensor_msgs__msg__BatteryState s_batMsg;
static char s_batFrame[] = "base_link";
static char s_batLoc[] = "3S_18650";
static char s_batSerial[] = "INA219";

static std_msgs__msg__String s_statusMsg;
static char s_statusBuf[128];

static geometry_msgs__msg__Twist s_cmdVelMsg;
static std_msgs__msg__Bool s_lidarEnMsg;
static std_msgs__msg__Bool s_resetOdomMsg;
static std_msgs__msg__UInt8 s_setModeMsg;
static std_msgs__msg__Bool s_otaEnMsg;

// ================= SUBSCRIPTION CALLBACKS =================
static void onCmdVel(const void* msgin) {
  const auto* msg = (const geometry_msgs__msg__Twist*)msgin;
  uint32_t now = millis();
  portENTER_CRITICAL(&g_robot.stateMux);
  // Neu nguoi dung dang giu nut lai tren Web (< 450ms) thi khong de /cmd_vel ghi de
  if (g_robot.lastWebDriveMs == 0 || (now - g_robot.lastWebDriveMs) > 450) {
    g_robot.cmdVelVx = (float)msg->linear.x;
    g_robot.cmdVelVyaw = (float)msg->angular.z;
    g_robot.lastCmdVelMs = now;
  }
  portEXIT_CRITICAL(&g_robot.stateMux);
}

static void onLidarEnable(const void* msgin) {
  const auto* msg = (const std_msgs__msg__Bool*)msgin;
  g_robot.lidarEnabled = msg->data;
}

static void onResetOdom(const void* msgin) {
  const auto* msg = (const std_msgs__msg__Bool*)msgin;
  if (msg->data) g_robot.resetOdomReq = true;
}

static void onSetMode(const void* msgin) {
  const auto* msg = (const std_msgs__msg__UInt8*)msgin;
  if (msg->data >= MODE_PC_AUTO && msg->data <= MODE_TX_MANUAL) {
    g_robot.controlMode = msg->data;
  }
}

static void onOtaEnable(const void* msgin) {
  const auto* msg = (const std_msgs__msg__Bool*)msgin;
  g_robot.otaModeActive = msg->data;
}

// ================= MESSAGE STATIC INITIALIZERS =================
static void initStaticMessages() {
  // 1. /scan
  memset(&s_scanMsg, 0, sizeof(s_scanMsg));
  s_scanMsg.header.frame_id.data = s_laserFrame;
  s_scanMsg.header.frame_id.size = strlen(s_laserFrame);
  s_scanMsg.header.frame_id.capacity = sizeof(s_laserFrame);
  s_scanMsg.ranges.data = s_scanRanges;
  s_scanMsg.ranges.size = LidarDriver::SCAN_POINTS;
  s_scanMsg.ranges.capacity = LidarDriver::SCAN_POINTS;
  const float inc = (2.0f * (float)M_PI) / (float)LidarDriver::SCAN_POINTS;
  s_scanMsg.angle_min = 0.0f;
  s_scanMsg.angle_increment = inc;
  s_scanMsg.angle_max = inc * (float)(LidarDriver::SCAN_POINTS - 1);
  s_scanMsg.range_min = 0.12f;
  s_scanMsg.range_max = 8.0f;
  s_scanMsg.scan_time = 0.14f;
  // Vi X2 quay CW duoc lat sang mang CCW 360 o, dat time_increment = 0.0 de slam_toolbox khong deskew nguoc chieu
  s_scanMsg.time_increment = 0.0f;

  // 2. /odom (child_frame_id = base_footprint, khop ekf.yaml)
  memset(&s_odomMsg, 0, sizeof(s_odomMsg));
  s_odomMsg.header.frame_id.data = s_odomFrame;
  s_odomMsg.header.frame_id.size = strlen(s_odomFrame);
  s_odomMsg.header.frame_id.capacity = sizeof(s_odomFrame);
  s_odomMsg.child_frame_id.data = s_baseFootprintFrame;
  s_odomMsg.child_frame_id.size = strlen(s_baseFootprintFrame);
  s_odomMsg.child_frame_id.capacity = sizeof(s_baseFootprintFrame);

  s_odomMsg.pose.covariance[0]  = 0.01;
  s_odomMsg.pose.covariance[7]  = 0.01;
  s_odomMsg.pose.covariance[14] = 1e6;
  s_odomMsg.pose.covariance[21] = 1e6;
  s_odomMsg.pose.covariance[28] = 1e6;
  s_odomMsg.pose.covariance[35] = 0.03;

  s_odomMsg.twist.covariance[0]  = 0.01;
  s_odomMsg.twist.covariance[7]  = 0.01; // vy = 0 (non-holonomic 2WD)
  s_odomMsg.twist.covariance[14] = 1e6;
  s_odomMsg.twist.covariance[21] = 1e6;
  s_odomMsg.twist.covariance[28] = 1e6;
  s_odomMsg.twist.covariance[35] = 0.03;

  // 3. /imu/data_raw (REP-145: orientation_covariance[0] = -1)
  memset(&s_imuMsg, 0, sizeof(s_imuMsg));
  s_imuMsg.header.frame_id.data = s_imuFrame;
  s_imuMsg.header.frame_id.size = strlen(s_imuFrame);
  s_imuMsg.header.frame_id.capacity = sizeof(s_imuFrame);
  s_imuMsg.orientation.w = 1.0;
  s_imuMsg.orientation_covariance[0] = -1.0;
  s_imuMsg.angular_velocity_covariance[0] = 0.001;
  s_imuMsg.angular_velocity_covariance[4] = 0.001;
  s_imuMsg.angular_velocity_covariance[8] = 0.001;
  s_imuMsg.linear_acceleration_covariance[0] = 0.01;
  s_imuMsg.linear_acceleration_covariance[4] = 0.01;
  s_imuMsg.linear_acceleration_covariance[8] = 0.01;

  // 4. /battery_state
  memset(&s_batMsg, 0, sizeof(s_batMsg));
  s_batMsg.header.frame_id.data = s_batFrame;
  s_batMsg.header.frame_id.size = strlen(s_batFrame);
  s_batMsg.header.frame_id.capacity = sizeof(s_batFrame);
  s_batMsg.location.data = s_batLoc;
  s_batMsg.location.size = strlen(s_batLoc);
  s_batMsg.location.capacity = sizeof(s_batLoc);
  s_batMsg.serial_number.data = s_batSerial;
  s_batMsg.serial_number.size = strlen(s_batSerial);
  s_batMsg.serial_number.capacity = sizeof(s_batSerial);
  s_batMsg.temperature = NAN;
  s_batMsg.charge = NAN;
  s_batMsg.capacity = NAN;
  s_batMsg.design_capacity = NAN;
  s_batMsg.power_supply_technology = sensor_msgs__msg__BatteryState__POWER_SUPPLY_TECHNOLOGY_LION;

  // 5. /robot_status
  memset(&s_statusMsg, 0, sizeof(s_statusMsg));
  s_statusMsg.data.data = s_statusBuf;
  s_statusMsg.data.size = 0;
  s_statusMsg.data.capacity = sizeof(s_statusBuf);
}

// ================= CLASS METHODS =================
void MicroRosNode::configureTransport() {
  char ip[32];
  uint16_t port = 8888;
  xSemaphoreTake(g_robot.cfgMutex, portMAX_DELAY);
  strlcpy(ip, g_robot.cfg.agentIp, sizeof(ip));
  port = g_robot.cfg.agentPort;
  xSemaphoreGive(g_robot.cfgMutex);

  s_locator.address.fromString(ip);
  s_locator.port = (int)port;

  rmw_uros_set_custom_transport(
    false,
    (void*)&s_locator,
    arduino_wifi_transport_open,
    arduino_wifi_transport_close,
    arduino_wifi_transport_write,
    arduino_wifi_transport_read
  );
}

void MicroRosNode::begin() {
  initStaticMessages();
  configureTransport();
}

bool MicroRosNode::createEntities() {
  s_allocator = rcl_get_default_allocator();
  if (rclc_support_init(&s_support, 0, NULL, &s_allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&s_node, "xeslam_esp32_node", "", &s_support) != RCL_RET_OK) {
    rclc_support_fini(&s_support);
    return false;
  }

  bool ok = true;
  ok &= (rclc_publisher_init_default(&s_pubScan, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), "/scan") == RCL_RET_OK);
  ok &= (rclc_publisher_init_default(&s_pubOdom, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/odom") == RCL_RET_OK);
  ok &= (rclc_publisher_init_best_effort(&s_pubImu, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "/imu/data_raw") == RCL_RET_OK);
  ok &= (rclc_publisher_init_best_effort(&s_pubBattery, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState), "/battery_state") == RCL_RET_OK);
  ok &= (rclc_publisher_init_best_effort(&s_pubStatus, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/robot_status") == RCL_RET_OK);

  ok &= (rclc_subscription_init_default(&s_subCmdVel, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel") == RCL_RET_OK);
  ok &= (rclc_subscription_init_default(&s_subLidarEn, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/lidar_enable") == RCL_RET_OK);
  ok &= (rclc_subscription_init_default(&s_subResetOdom, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/reset_odom") == RCL_RET_OK);
  ok &= (rclc_subscription_init_default(&s_subSetMode, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8), "/set_mode") == RCL_RET_OK);
  ok &= (rclc_subscription_init_default(&s_subOtaEn, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/ota_enable") == RCL_RET_OK);

  ok &= (rclc_executor_init(&s_executor, &s_support.context, 5, &s_allocator) == RCL_RET_OK);
  ok &= (rclc_executor_add_subscription(&s_executor, &s_subCmdVel, &s_cmdVelMsg, &onCmdVel, ON_NEW_DATA) == RCL_RET_OK);
  ok &= (rclc_executor_add_subscription(&s_executor, &s_subLidarEn, &s_lidarEnMsg, &onLidarEnable, ON_NEW_DATA) == RCL_RET_OK);
  ok &= (rclc_executor_add_subscription(&s_executor, &s_subResetOdom, &s_resetOdomMsg, &onResetOdom, ON_NEW_DATA) == RCL_RET_OK);
  ok &= (rclc_executor_add_subscription(&s_executor, &s_subSetMode, &s_setModeMsg, &onSetMode, ON_NEW_DATA) == RCL_RET_OK);
  ok &= (rclc_executor_add_subscription(&s_executor, &s_subOtaEn, &s_otaEnMsg, &onOtaEnable, ON_NEW_DATA) == RCL_RET_OK);

  if (!ok) {
    destroyEntities();
    return false;
  }

  rmw_uros_sync_session(500);
  _lastSyncMs = millis();
  _pingFailCount = 0;
  _pubFailCount = 0;
  _entitiesCreated = true;

  Serial.println("[ROS] Da ket noi micro-ROS Agent & tao du 5 pub / 5 sub!");
  return true;
}

static inline void ignoreRcl(rcl_ret_t rc) { (void)rc; }

void MicroRosNode::destroyEntities() {
  rmw_context_t* rmwCtx = rcl_context_get_rmw_context(&s_support.context);
  if (rmwCtx != nullptr) {
    ignoreRcl(rmw_uros_set_context_entity_destroy_session_timeout(rmwCtx, 0));
  }

  ignoreRcl(rcl_publisher_fini(&s_pubScan, &s_node));
  ignoreRcl(rcl_publisher_fini(&s_pubOdom, &s_node));
  ignoreRcl(rcl_publisher_fini(&s_pubImu, &s_node));
  ignoreRcl(rcl_publisher_fini(&s_pubBattery, &s_node));
  ignoreRcl(rcl_publisher_fini(&s_pubStatus, &s_node));

  ignoreRcl(rcl_subscription_fini(&s_subCmdVel, &s_node));
  ignoreRcl(rcl_subscription_fini(&s_subLidarEn, &s_node));
  ignoreRcl(rcl_subscription_fini(&s_subResetOdom, &s_node));
  ignoreRcl(rcl_subscription_fini(&s_subSetMode, &s_node));
  ignoreRcl(rcl_subscription_fini(&s_subOtaEn, &s_node));

  ignoreRcl(rclc_executor_fini(&s_executor));
  ignoreRcl(rcl_node_fini(&s_node));
  ignoreRcl(rclc_support_fini(&s_support));

  if (_entitiesCreated) {
    Serial.println("[ROS] Da dong session micro-ROS cleanly.");
  }
  _entitiesCreated = false;
}

void MicroRosNode::fillStampFromAge(uint32_t sampleMs, int32_t& outSec, uint32_t& outNanosec) {
  int64_t epoch = rmw_uros_epoch_nanos();
  int64_t ageNs = (int64_t)(uint32_t)(millis() - sampleMs) * 1000000LL;
  int64_t stampNs = (epoch > 0) ? (epoch - ageNs) : ((int64_t)sampleMs * 1000000LL);
  if (stampNs < 0) stampNs = 0;
  outSec = (int32_t)(stampNs / 1000000000LL);
  outNanosec = (uint32_t)(stampNs % 1000000000LL);
}

void MicroRosNode::fillStampNow(int32_t& outSec, uint32_t& outNanosec) {
  int64_t epoch = rmw_uros_epoch_nanos();
  int64_t stampNs = (epoch > 0) ? epoch : ((int64_t)millis() * 1000000LL);
  outSec = (int32_t)(stampNs / 1000000000LL);
  outNanosec = (uint32_t)(stampNs % 1000000000LL);
}

void MicroRosNode::publishScanIfReady(LidarDriver& lidar) {
  float scanTimeSec = 0.14f;
  if (!lidar.consumeScan(s_scanRanges, scanTimeSec)) return;

  s_scanMsg.scan_time = scanTimeSec;
  s_scanMsg.time_increment = 0.0f;

  // Dat timestamp tai thoi diem giua vong quet (midpoint) de giam sai so goc khi xe xoay
  int64_t epoch = rmw_uros_epoch_nanos();
  int64_t stampNs = (epoch > 0) ? (epoch - (int64_t)(scanTimeSec * 0.5e9f))
                                : ((int64_t)millis() * 1000000LL);
  if (stampNs < 0) stampNs = 0;
  s_scanMsg.header.stamp.sec = (int32_t)(stampNs / 1000000000LL);
  s_scanMsg.header.stamp.nanosec = (uint32_t)(stampNs % 1000000000LL);

  if (rcl_publish(&s_pubScan, &s_scanMsg, NULL) == RCL_RET_OK) {
    _pubFailCount = 0;
    g_robot.rosStreamOk = true;
  } else {
    _pubFailCount++;
    g_robot.rosStreamOk = false;
  }
}

void MicroRosNode::publishOdomIfReady() {
  uint32_t now = millis();
  if (now - _lastOdomPubMs < ODOM_PUBLISH_MS) return;

  OdomData o;
  portENTER_CRITICAL(&g_robot.stateMux);
  o = g_robot.odom;
  g_robot.odom.fresh = false;
  portEXIT_CRITICAL(&g_robot.stateMux);
  if (!o.fresh) return;

  _lastOdomPubMs = now;
  fillStampFromAge(o.sampleMs, s_odomMsg.header.stamp.sec, s_odomMsg.header.stamp.nanosec);

  s_odomMsg.pose.pose.position.x = o.x;
  s_odomMsg.pose.pose.position.y = o.y;
  s_odomMsg.pose.pose.position.z = 0.0;
  s_odomMsg.pose.pose.orientation.x = 0.0;
  s_odomMsg.pose.pose.orientation.y = 0.0;
  s_odomMsg.pose.pose.orientation.z = sin(o.theta * 0.5);
  s_odomMsg.pose.pose.orientation.w = cos(o.theta * 0.5);

  s_odomMsg.twist.twist.linear.x = o.vx;
  s_odomMsg.twist.twist.linear.y = 0.0;
  s_odomMsg.twist.twist.linear.z = 0.0;
  s_odomMsg.twist.twist.angular.x = 0.0;
  s_odomMsg.twist.twist.angular.y = 0.0;
  s_odomMsg.twist.twist.angular.z = o.vyaw;

  if (rcl_publish(&s_pubOdom, &s_odomMsg, NULL) == RCL_RET_OK) {
    _pubFailCount = 0;
  } else {
    _pubFailCount++;
  }
}

void MicroRosNode::publishImuIfReady() {
  uint32_t now = millis();
  if (now - _lastImuPubMs < IMU_PUBLISH_MS) return;

  ImuData imu;
  portENTER_CRITICAL(&g_robot.stateMux);
  imu = g_robot.imu;
  g_robot.imu.fresh = false;
  portEXIT_CRITICAL(&g_robot.stateMux);
  if (!imu.fresh || imu.health != IMU_OK) return;

  _lastImuPubMs = now;
  fillStampFromAge(imu.sampleMs, s_imuMsg.header.stamp.sec, s_imuMsg.header.stamp.nanosec);

  s_imuMsg.linear_acceleration.x = imu.ax;
  s_imuMsg.linear_acceleration.y = imu.ay;
  s_imuMsg.linear_acceleration.z = imu.az;

  s_imuMsg.angular_velocity.x = imu.gx;
  s_imuMsg.angular_velocity.y = imu.gy;
  s_imuMsg.angular_velocity.z = imu.gz;

  ignoreRcl(rcl_publish(&s_pubImu, &s_imuMsg, NULL));
}

void MicroRosNode::publishBatteryIfDue() {
  uint32_t now = millis();
  if (now - _lastBatPubMs < BATTERY_PUBLISH_MS) return;
  _lastBatPubMs = now;

  PowerData pwr;
  portENTER_CRITICAL(&g_robot.stateMux);
  pwr = g_robot.power;
  portEXIT_CRITICAL(&g_robot.stateMux);

  fillStampNow(s_batMsg.header.stamp.sec, s_batMsg.header.stamp.nanosec);
  s_batMsg.voltage = pwr.voltageV;
  s_batMsg.current = -(pwr.currentMa / 1000.0f); // ROS convention: am khi dang xa
  s_batMsg.percentage = (float)pwr.batteryPct / 100.0f;
  s_batMsg.present = pwr.inaOk;
  s_batMsg.power_supply_status = sensor_msgs__msg__BatteryState__POWER_SUPPLY_STATUS_DISCHARGING;
  s_batMsg.power_supply_health = pwr.lowBattery
    ? (uint8_t)sensor_msgs__msg__BatteryState__POWER_SUPPLY_HEALTH_DEAD
    : (uint8_t)sensor_msgs__msg__BatteryState__POWER_SUPPLY_HEALTH_GOOD;

  ignoreRcl(rcl_publish(&s_pubBattery, &s_batMsg, NULL));
}

void MicroRosNode::publishStatusIfDue() {
  uint32_t now = millis();
  if (now - _lastStatusPubMs < STATUS_PUBLISH_MS) return;
  _lastStatusPubMs = now;

  int n = snprintf(
    s_statusBuf, sizeof(s_statusBuf),
    "mode=%u rssi=%d lidar=%.1f imu=%u enc=%u%u sbus=%u bat=%d%%",
    (unsigned)g_robot.controlMode,
    (int)g_robot.wifiRssi,
    g_robot.lidarHz,
    (unsigned)g_robot.imu.health,
    g_robot.motor.encLeftOk ? 1u : 0u,
    g_robot.motor.encRightOk ? 1u : 0u,
    (g_robot.sbus.connected && !g_robot.sbus.failsafe) ? 1u : 0u,
    g_robot.power.batteryPct
  );
  s_statusMsg.data.size = (n > 0) ? (size_t)min(n, (int)sizeof(s_statusBuf) - 1) : 0;
  ignoreRcl(rcl_publish(&s_pubStatus, &s_statusMsg, NULL));
}

void MicroRosNode::loop(LidarDriver& lidar, bool forceReconnect) {
  uint32_t now = millis();

  // 1. Khi OTA dang bat -> tam dung micro-ROS cleanly
  if (g_robot.otaModeActive) {
    if (_entitiesCreated) destroyEntities();
    g_robot.agentState = AGENT_OTA_PAUSED;
    g_robot.rosStreamOk = false;
    return;
  }

  // 2. Neu user doi IP/Port Agent tren Web -> ket noi lai voi locator moi
  if (forceReconnect) {
    if (_entitiesCreated) destroyEntities();
    configureTransport();
  }

  bool wifiOk = g_robot.wifiConnected;
  uint8_t mode = g_robot.controlMode;

  // 3. Mat Wi-Fi -> dong session
  if (!wifiOk) {
    if (_entitiesCreated) destroyEntities();
    g_robot.rosStreamOk = false;
    g_robot.agentState = (mode == MODE_TX_MANUAL) ? AGENT_STANDBY : AGENT_OFFLINE;
    return;
  }

  // 4. Chua ket noi Agent
  if (!_entitiesCreated) {
    // Luat SPEC: o TX MANUAL neu da mat ket noi thi KHONG tu dong ket noi lai
    if (mode == MODE_TX_MANUAL) {
      g_robot.agentState = AGENT_STANDBY;
      g_robot.rosStreamOk = false;
      return;
    }

    // O PC_AUTO & HYBRID -> tu dong ping Agent ngam moi 1.5s (timeout ngan 100ms)
    g_robot.agentState = AGENT_WAITING;
    if (now - _lastPingTryMs >= 1500) {
      _lastPingTryMs = now;
      configureTransport();
      if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
        if (createEntities()) {
          g_robot.agentState = AGENT_CONNECTED;
          g_robot.rosStreamOk = true;
        }
      }
    }
    return;
  }

  // 5. Dang ket noi Agent -> publish & spin
  g_robot.agentState = AGENT_CONNECTED;
  rclc_executor_spin_some(&s_executor, RCL_MS_TO_NS(1));

  publishScanIfReady(lidar);
  publishOdomIfReady();
  publishImuIfReady();
  publishBatteryIfDue();
  publishStatusIfDue();

  // Dong bo dong ho epoch PC moi 30s
  if (now - _lastSyncMs >= 30000) {
    _lastSyncMs = now;
    rmw_uros_sync_session(250);
  }

  // Kiem tra Agent con song moi 4s (hoac neu publish loi lien tuc)
  if ((now - _lastPingTryMs >= 4000) || (_pubFailCount >= 15)) {
    _lastPingTryMs = now;
    if (rmw_uros_ping_agent(150, 1) == RMW_RET_OK) {
      _pingFailCount = 0;
    } else {
      if (++_pingFailCount >= 2 || _pubFailCount >= 15) {
        Serial.println("[ROS] Mat ket noi Agent!");
        destroyEntities();
        g_robot.rosStreamOk = false;
        g_robot.agentState = (mode == MODE_TX_MANUAL) ? AGENT_STANDBY : AGENT_WAITING;
      }
    }
  }
}
