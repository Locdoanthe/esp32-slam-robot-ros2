// 1
#include <Arduino.h>
#include <WiFi.h>
#include <math.h>
#include <LDS_YDLIDAR_X2_X2L.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/laser_scan.h>

// --- CHAN KET NOI ---
#define LIDAR_RX_PIN 4    // YDLIDAR TX -> GPIO 4 (RX UART2)
#define LIDAR_MC_PIN 17   // YDLIDAR M_C -> GPIO 17
#define SCAN_POINTS 360
#define MIN_POINTS_PER_SCAN 200  // vong quet it hon so nay thi bo qua (tranh publish vong rong)
#define FLIP_TO_CCW 1            // X2 quay cung chieu kim dong ho, ROS can nguoc chieu -> dao chieu

// --- WI-FI & AGENT ---
char ssid[] = "YOUR_WIFI_SSID";
char password[] = "YOUR_WIFI_PASSWORD";
char agent_ip[] = "192.168.1.100";
size_t agent_port = 8888;

LDS_YDLIDAR_X2_X2L lidar;
HardwareSerial LidarSerial(2);

rcl_publisher_t publisher;
sensor_msgs__msg__LaserScan scan_msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

float scan_ranges[SCAN_POINTS];     // buffer dang gom du lieu
float publish_ranges[SCAN_POINTS];  // buffer da chot, dung de publish
char frame_id[] = "laser_frame";

bool scan_ready = false;
float last_angle = 0.0f;
int rev_points = 0;                 // so diem hop le cua vong dang gom

unsigned long last_scan_time_ms = 0;
unsigned long last_sync_ms = 0;
unsigned long last_log_time = 0;
int valid_points_count = 0;
int scans_published_sec = 0;
int publish_fail_count = 0;

void clear_scan_buffer() {
  for (int i = 0; i < SCAN_POINTS; i++) scan_ranges[i] = INFINITY;
}

// Callback nhan tung diem tu LDS
void lidar_scan_point_callback(float angle_deg, float distance_mm, float quality, bool scan_completed) {
  bool wrapped = (angle_deg < last_angle) && ((last_angle - angle_deg) > 180.0f);
  last_angle = angle_deg;

  // Het 1 vong -> chot du lieu NGAY TRONG callback, truoc khi ghi diem dau cua vong moi
  if ((scan_completed || wrapped) && rev_points >= MIN_POINTS_PER_SCAN && !scan_ready) {
    memcpy(publish_ranges, scan_ranges, sizeof(scan_ranges));
    scan_ready = true;
    clear_scan_buffer();
    rev_points = 0;
  }

  int index = (int)(angle_deg + 0.5f) % SCAN_POINTS;
  if (index < 0) index += SCAN_POINTS;
#if FLIP_TO_CCW
  index = (SCAN_POINTS - index) % SCAN_POINTS;
#endif

  float dist_m = distance_mm / 1000.0f;
  if (dist_m >= 0.12f && dist_m <= 8.0f) {
    scan_ranges[index] = dist_m;
    rev_points++;
    valid_points_count++;
  }
}

void lidar_motor_pin_callback(float value, LDS::lds_pin_t lidar_pin) {
  if (lidar_pin == LDS::LDS_MOTOR_EN_PIN) {
    digitalWrite(LIDAR_MC_PIN, (value > 0) ? HIGH : LOW);
  }
}

int lidar_serial_read_callback() {
  return LidarSerial.read();
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== YDLIDAR X2 + MICRO-ROS ===");

  pinMode(LIDAR_MC_PIN, OUTPUT);
  digitalWrite(LIDAR_MC_PIN, LOW);  // chua quay vi chua san sang

  // Buffer RX lon de khong mat byte khi publish Wi-Fi (PHAI goi truoc begin)
  LidarSerial.setRxBufferSize(4096);
  LidarSerial.begin(115200, SERIAL_8N1, LIDAR_RX_PIN, -1);

  lidar.setScanPointCallback(lidar_scan_point_callback);
  lidar.setMotorPinCallback(lidar_motor_pin_callback);
  lidar.setSerialReadCallback(lidar_serial_read_callback);
  lidar.init();
  clear_scan_buffer();

  // Wi-Fi
  Serial.printf("Dang ket noi Wi-Fi '%s' ", ssid);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.print("\nIP ESP32: ");
  Serial.println(WiFi.localIP());

  // micro-ROS agent
  set_microros_wifi_transports(ssid, password, agent_ip, agent_port);
  WiFi.setSleep(false);  // giam do tre / mat goi
  while (rmw_uros_ping_agent(1000, 3) != RMW_RET_OK) {
    Serial.println("[CHO AGENT] Chua thay micro_ros_agent...");
    delay(1000);
  }
  Serial.println("[OK AGENT]");

  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "ydlidar_x2_node", "", &support);
  rclc_publisher_init_default(
    &publisher, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
    "/scan");  // giu RELIABLE: 360 float > MTU, best-effort se khong gui duoc

  // Dong bo thoi gian voi PC de timestamp khop TF/SLAM
  rmw_uros_sync_session(1000);
  last_sync_ms = millis();

  scan_msg.ranges.data = publish_ranges;
  scan_msg.ranges.size = SCAN_POINTS;
  scan_msg.ranges.capacity = SCAN_POINTS;
  scan_msg.header.frame_id.data = frame_id;
  scan_msg.header.frame_id.size = strlen(frame_id);
  scan_msg.header.frame_id.capacity = sizeof(frame_id);

  const float inc = (2.0f * M_PI) / SCAN_POINTS;
  scan_msg.angle_min = 0.0f;
  scan_msg.angle_increment = inc;
  scan_msg.angle_max = 2.0f * M_PI - inc;
  scan_msg.range_min = 0.12f;
  scan_msg.range_max = 8.0f;
  scan_msg.scan_time = 0.14f;  // gia tri mac dinh ~7Hz, se cap nhat khi do duoc
  scan_msg.time_increment = scan_msg.scan_time / SCAN_POINTS;

  rclc_executor_init(&executor, &support.context, 1, &allocator);

  // Chi bat LiDAR khi moi thu da san sang, va xoa du lieu rac tich luy trong UART
  while (LidarSerial.available()) LidarSerial.read();
  digitalWrite(LIDAR_MC_PIN, HIGH);
  lidar.start();
  Serial.println("[HOAN TAT] Dang publish /scan\n");
}

void loop() {
  lidar.loop();

  if (scan_ready) {
    scan_ready = false;
    unsigned long now_ms = millis();

    if (last_scan_time_ms > 0) {
      float d = (now_ms - last_scan_time_ms) / 1000.0f;
      if (d > 0.05f && d < 1.0f) {
        scan_msg.scan_time = d;
        scan_msg.time_increment = d / SCAN_POINTS;
      }
    }
    last_scan_time_ms = now_ms;

    // Timestamp = thoi diem BAT DAU vong quet, theo gio epoch cua PC
    int64_t stamp_ns = rmw_uros_epoch_nanos();
    if (stamp_ns > 0) {
      stamp_ns -= (int64_t)(scan_msg.scan_time * 1e9f);
    } else {
      stamp_ns = (int64_t)now_ms * 1000000LL;  // chua dong bo duoc -> fallback
    }
    scan_msg.header.stamp.sec = (int32_t)(stamp_ns / 1000000000LL);
    scan_msg.header.stamp.nanosec = (uint32_t)(stamp_ns % 1000000000LL);

    rcl_ret_t rc = rcl_publish(&publisher, &scan_msg, NULL);
    if (rc == RCL_RET_OK) {
      scans_published_sec++;
      publish_fail_count = 0;
    } else {
      Serial.printf("[LOI PUBLISH] rc=%d\n", rc);
      if (++publish_fail_count >= 20) ESP.restart();  // mat agent -> khoi dong lai de ket noi lai
    }

    // Dong bo lai dong ho moi 30s (chong troi gio)
    if (now_ms - last_sync_ms > 30000) {
      rmw_uros_sync_session(500);
      last_sync_ms = now_ms;
    }
  }

  if (millis() - last_log_time >= 2000) {
    last_log_time = millis();
    if (scans_published_sec > 0) {
      Serial.printf("[RUNNING] %.1f Hz | diem hop le/2s: %d\n", scans_published_sec / 2.0f, valid_points_count);
    } else {
      Serial.printf("[CANH BAO] Chua co du lieu LiDAR (UART2 cho: %d byte) -> kiem tra TX->GPIO4 & 5V\n",
                    LidarSerial.available());
    }
    scans_published_sec = 0;
    valid_points_count = 0;
  }

  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));
}