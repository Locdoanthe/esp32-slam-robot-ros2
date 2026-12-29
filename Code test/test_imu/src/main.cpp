// 1
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <MPU6050_light.h>
 
// --- THU VIEN MICRO-ROS (micro_ros_arduino, giong sketch LiDAR/odom) ---
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>
#include <rosidl_runtime_c/string_functions.h>
 
// --- CAU HINH WI-FI & AGENT ---
char ssid[] = "YOUR_WIFI_SSID";
char password[] = "YOUR_WIFI_PASSWORD";
char agent_ip[] = "192.168.1.100";   // IP may Ubuntu chay micro_ros_agent (kiem tra bang `hostname -I`)
size_t agent_port = 8888;
 
// --- CHAN I2C ---
#define I2C_SDA 27
#define I2C_SCL 14
 
MPU6050 mpu(Wire);
 
// --- THONG SO LOC NHIEU ---
const float GRAVITY = 9.80665f;
const uint32_t SAMPLE_US  = 5000;     // lay mau 200 Hz
const uint32_t PUBLISH_MS = 20;       // gui 50 Hz
 
const float ACC_ALPHA  = 0.20f;       // fc ~ 8 Hz
const float GYRO_ALPHA = 0.30f;       // fc ~ 14 Hz
const float GYRO_DEADBAND = 0.005f;   // rad/s
 
// Dau truc REP-103 (X toi, Y trai, Z len)
const float SIGN_X = 1.0f, SIGN_Y = 1.0f, SIGN_Z = 1.0f;
 
// --- TRANG THAI ---
float fax, fay, faz, fgx, fgy, fgz;
bool filterInit = false;
uint32_t lastSampleUs = 0;
uint32_t lastPubMs = 0;
uint32_t lastSyncMs = 0;
uint32_t lastPingMs = 0;
uint32_t lastLogMs = 0;
uint32_t lastTrySyncMs = 0;
int pubCount = 0;
int pubFailCount = 0;
int pingFailCount = 0;
 
// --- MICRO-ROS ---
rcl_publisher_t imu_pub;
sensor_msgs__msg__Imu imu_msg;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
 
// Loi thi bao ra Serial roi khoi dong lai (thay vi treo im lang)
#define RCCHECK(fn) { rcl_ret_t rc_ = fn; if (rc_ != RCL_RET_OK) { \
  Serial.printf("[LOI ROS] %s rc=%d -> khoi dong lai\n", #fn, (int)rc_); delay(1000); ESP.restart(); } }
 
void sampleImu() {
  mpu.update();
 
  float ax = mpu.getAccX() * GRAVITY * SIGN_X;
  float ay = mpu.getAccY() * GRAVITY * SIGN_Y;
  float az = mpu.getAccZ() * GRAVITY * SIGN_Z;
  float gx = mpu.getGyroX() * DEG_TO_RAD * SIGN_X;
  float gy = mpu.getGyroY() * DEG_TO_RAD * SIGN_Y;
  float gz = mpu.getGyroZ() * DEG_TO_RAD * SIGN_Z;
 
  if (!filterInit) {
    fax = ax; fay = ay; faz = az;
    fgx = gx; fgy = gy; fgz = gz;
    filterInit = true;
    return;
  }
 
  fax += ACC_ALPHA  * (ax - fax);
  fay += ACC_ALPHA  * (ay - fay);
  faz += ACC_ALPHA  * (az - faz);
  fgx += GYRO_ALPHA * (gx - fgx);
  fgy += GYRO_ALPHA * (gy - fgy);
  fgz += GYRO_ALPHA * (gz - fgz);
}
 
void initImuMsg() {
  sensor_msgs__msg__Imu__init(&imu_msg);
  rosidl_runtime_c__String__assign(&imu_msg.header.frame_id, "imu_link");
 
  // Quaternion don vi (khong dung, tranh gia tri khong hop le)
  imu_msg.orientation.x = 0.0;
  imu_msg.orientation.y = 0.0;
  imu_msg.orientation.z = 0.0;
  imu_msg.orientation.w = 1.0;
 
  for (int i = 0; i < 9; i++) {
    imu_msg.orientation_covariance[i] = 0.0;
    imu_msg.angular_velocity_covariance[i] = 0.0;
    imu_msg.linear_acceleration_covariance[i] = 0.0;
  }
  imu_msg.orientation_covariance[0] = -1.0;   // REP-145: khong co orientation
 
  imu_msg.angular_velocity_covariance[0] = 0.0002;
  imu_msg.angular_velocity_covariance[4] = 0.0002;
  imu_msg.angular_velocity_covariance[8] = 0.0002;
 
  imu_msg.linear_acceleration_covariance[0] = 0.01;
  imu_msg.linear_acceleration_covariance[4] = 0.01;
  imu_msg.linear_acceleration_covariance[8] = 0.01;
}
 
void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
 
  // 1. MPU6500: khoi tao + calibrate TRUOC khi ket noi Wi-Fi
  byte status = mpu.begin();
  while (status != 0) {
    Serial.printf("[LOI] MPU begin() = %d (2 = sai day/dia chi I2C)\n", status);
    delay(1000);
    status = mpu.begin();
  }
  Serial.printf("WHO_AM_I = 0x%02X (MPU6500 = 0x70)\n", mpu.readData(0x75));
 
  mpu.writeData(0x1A, 0x03);  // DLPF gyro ~41 Hz
  mpu.writeData(0x1D, 0x03);  // DLPF accel ~44.8 Hz (MPU6500)
 
  Serial.println("Dang calibrate, GIU XE NAM PHANG VA DUNG YEN...");
  delay(1000);
  mpu.calcOffsets();
  Serial.println("Calibrate xong!");
 
  // 2. Wi-Fi
  Serial.printf("Dang ket noi Wi-Fi '%s' ", ssid);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.print("\nIP ESP32: ");
  Serial.println(WiFi.localIP());
 
  // 3. micro-ROS agent: cho agent san sang roi moi khoi tao ROS
  set_microros_wifi_transports(ssid, password, agent_ip, agent_port);
  WiFi.setSleep(false);   // giam tre / mat goi de giu 50 Hz on dinh
  while (rmw_uros_ping_agent(1000, 3) != RMW_RET_OK) {
    Serial.println("[CHO AGENT] Chua thay micro_ros_agent...");
    delay(500);
  }
  Serial.println("[OK AGENT]");
 
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "esp32_imu_node", "", &support));
 
  // Best-effort: Imu ~330 byte < MTU 512 nen khong bi phan manh
  RCCHECK(rclc_publisher_init_best_effort(
    &imu_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
    "imu"));
 
  initImuMsg();
 
  // Dong bo dong ho voi PC (thu toi da 5 lan)
  for (int i = 0; i < 5; i++) {
    if (rmw_uros_sync_session(1000) == RMW_RET_OK) break;
    delay(200);
  }
 
  lastSampleUs = micros();
  lastPubMs = lastSyncMs = lastPingMs = lastLogMs = millis();
  Serial.println("Dang gui /imu (50 Hz)");
}
 
void loop() {
  // 1. Lay mau + loc EMA deu 200 Hz
  uint32_t nowUs = micros();
  uint32_t elapsed = (uint32_t)(nowUs - lastSampleUs);
  if (elapsed >= SAMPLE_US) {
    if (elapsed > 5 * SAMPLE_US) lastSampleUs = nowUs;
    else lastSampleUs += SAMPLE_US;
    sampleImu();
  }
 
  uint32_t nowMs = millis();
 
  // 2. Publish 50 Hz
  if (nowMs - lastPubMs >= PUBLISH_MS && filterInit) {
    lastPubMs = nowMs;
 
    int64_t time_ns = rmw_uros_epoch_nanos();
    if (time_ns <= 0) {
      // Chua dong bo duoc gio: KHONG gui, thu dong bo lai moi 1s
      if (nowMs - lastTrySyncMs > 1000) {
        lastTrySyncMs = nowMs;
        rmw_uros_sync_session(500);
      }
    } else {
      imu_msg.header.stamp.sec = (int32_t)(time_ns / 1000000000LL);
      imu_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);
 
      imu_msg.linear_acceleration.x = fax;
      imu_msg.linear_acceleration.y = fay;
      imu_msg.linear_acceleration.z = faz;
 
      imu_msg.angular_velocity.x = (fabsf(fgx) < GYRO_DEADBAND) ? 0.0f : fgx;
      imu_msg.angular_velocity.y = (fabsf(fgy) < GYRO_DEADBAND) ? 0.0f : fgy;
      imu_msg.angular_velocity.z = (fabsf(fgz) < GYRO_DEADBAND) ? 0.0f : fgz;
 
      rcl_ret_t rc = rcl_publish(&imu_pub, &imu_msg, NULL);
      if (rc == RCL_RET_OK) {
        pubCount++;
        pubFailCount = 0;
      } else if (++pubFailCount >= 50) {
        Serial.println("[RESTART] publish /imu loi lien tuc");
        delay(100);
        ESP.restart();
      }
    }
  }
 
  // 3. Dong bo lai dong ho moi 30s
  if (nowMs - lastSyncMs > 30000) {
    lastSyncMs = nowMs;
    rmw_uros_sync_session(500);
  }
 
  // 4. Kiem tra agent con song moi 3s (best-effort khong bao loi khi mat agent)
  if (nowMs - lastPingMs > 3000) {
    lastPingMs = nowMs;
    if (rmw_uros_ping_agent(200, 1) == RMW_RET_OK) {
      pingFailCount = 0;
    } else if (++pingFailCount >= 3) {
      Serial.println("[RESTART] mat ket noi micro-ROS agent");
      delay(100);
      ESP.restart();
    }
  }
 
  // 5. Log toc do gui moi 2s
  if (nowMs - lastLogMs >= 2000) {
    Serial.printf("[RUNNING] /imu %.1f Hz | gz=%.4f rad/s\n", pubCount / 2.0f, fgz);
    pubCount = 0;
    lastLogMs = nowMs;
  }
}
 