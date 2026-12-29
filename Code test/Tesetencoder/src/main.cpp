// 1
#include <Arduino.h>
#include <WiFi.h>
#include <math.h>
#include <freertos/semphr.h>
#include <ESP32Encoder.h>
 
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <nav_msgs/msg/odometry.h>
 
// --- WI-FI & MICRO-ROS AGENT ---
char ssid[] = "YOUR_WIFI_SSID";
char password[] = "YOUR_WIFI_PASSWORD";
char agent_ip[] = "192.168.1.100";
size_t agent_port = 8888;
 
// --- CHAN BANH TRAI ---
#define ENC_L_A 36
#define ENC_L_B 39
#define MOT_L_IN1 33
#define MOT_L_IN2 32
 
// --- CHAN BANH PHAI ---
#define ENC_R_A 34
#define ENC_R_B 35
#define MOT_R_IN1 26
#define MOT_R_IN2 25
 
// --- PWM DRV8870 ---
#define PWM_FREQ 20000
#define PWM_RES 8
#define SLOW_DECAY 1
 
// --- THONG SO CO KHI & DONG CO ---
const float  TICKS_PER_REV  = 1320.0f;  // do thuc te roi sua lai
const double WHEEL_DIAMETER = 0.065;    // m
const double WHEEL_BASE     = 0.200;    // [QUAN TRONG] do khoang cach tam 2 banh (m) roi sua lai
const double DIST_CAL       = 1.0;      // he so hieu chinh quang duong (vd odom bao 0.95m / thuc 1.00m -> 1.0/0.95)
const double METERS_PER_TICK = (M_PI * WHEEL_DIAMETER) / (double)TICKS_PER_REV * DIST_CAL;
 
const float MAX_RPM = 330.0f;
const unsigned long CONTROL_MS = 50;   // chu ky PID + odom (20Hz)
const float RPM_ALPHA = 0.4f;
 
// --- DAU: DOI THANH -1 NEU SAI ---
const int DIR_L = 1, ENC_SIGN_L = 1;
const int DIR_R = 1, ENC_SIGN_R = 1;
 
// --- HE SO PID (chinh qua Serial: p, i, d) ---
float Kp = 0.5f;
float Ki = 2.0f;
float Kd = 0.0f;
float Kff = 255.0f / MAX_RPM;
 
struct Wheel {
  ESP32Encoder enc;
  uint8_t in1, in2;
  int dir, encSign;
  int64_t prevTicks;
  float rpm;
  float target;
  float integ;
  float prevErr;
  int pwm;
  int badCount;
  bool fault;
};
 
Wheel L, R;
SemaphoreHandle_t ctrlMutex;   // bao ve Wheel khi loop() va task cung truy cap
 
// --- ODOMETRY (chi task dieu khien ghi) ---
double odomX = 0.0, odomY = 0.0, odomTheta = 0.0;
int64_t lastOdomTicksL = 0, lastOdomTicksR = 0;
volatile bool resetOdomReq = false;
 
struct OdomSnap {
  double x, y, theta;
  float vx, vth;
  uint32_t sampleMs;
  bool fresh;
};
OdomSnap snap = {0, 0, 0, 0, 0, 0, false};
portMUX_TYPE odomMux = portMUX_INITIALIZER_UNLOCKED;
OdomSnap shown = {0, 0, 0, 0, 0, 0, false};   // ban cuoi cung da publish (de in log)
 
// --- MICRO-ROS ---
rcl_publisher_t odom_pub;
nav_msgs__msg__Odometry odom_msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
char odom_frame_id[] = "odom";
char child_frame_id[] = "base_link";
 
int pubFailCount = 0;
int pingFailCount = 0;
unsigned long lastSyncMs = 0, lastPingMs = 0, lastPrintMs = 0;
 
// ---------- PWM tuong thich core 2.x va 3.x ----------
static uint8_t pinCh[40];
static uint8_t nextCh = 0;
 
void pwmAttach(uint8_t pin) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, PWM_FREQ, PWM_RES);
#else
  pinCh[pin] = nextCh;
  ledcSetup(nextCh, PWM_FREQ, PWM_RES);
  ledcAttachPin(pin, nextCh);
  nextCh++;
#endif
}
 
void pwmWrite(uint8_t pin, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(pinCh[pin], duty);
#endif
}
 
// cmd: -255..255, 0 = phanh
void driveMotor(const Wheel& w, int cmd) {
  cmd = constrain(cmd * w.dir, -255, 255);
  int mag = abs(cmd);
  if (cmd == 0) {
    pwmWrite(w.in1, 255);
    pwmWrite(w.in2, 255);
    return;
  }
#if SLOW_DECAY
  if (cmd > 0) {
    pwmWrite(w.in1, 255);
    pwmWrite(w.in2, 255 - mag);
  } else {
    pwmWrite(w.in1, 255 - mag);
    pwmWrite(w.in2, 255);
  }
#else
  if (cmd > 0) {
    pwmWrite(w.in1, mag);
    pwmWrite(w.in2, 0);
  } else {
    pwmWrite(w.in1, 0);
    pwmWrite(w.in2, mag);
  }
#endif
}
 
void setTarget(Wheel& w, float rpm) {
  w.target = constrain(rpm, -MAX_RPM, MAX_RPM);
  w.integ = 0;
  w.prevErr = 0;
  w.badCount = 0;
  w.fault = false;
}
 
// Goi tu loop(): co khoa de khong dam nhau voi task dieu khien
void setTargetSafe(Wheel& w, float rpm) {
  xSemaphoreTake(ctrlMutex, portMAX_DELAY);
  setTarget(w, rpm);
  xSemaphoreGive(ctrlMutex);
}
 
void updateWheel(Wheel& w, float dt) {
  int64_t t = w.enc.getCount() * w.encSign;
  float raw = ((float)(t - w.prevTicks) / TICKS_PER_REV) / dt * 60.0f;
  w.prevTicks = t;
  w.rpm += RPM_ALPHA * (raw - w.rpm);
 
  if (w.fault || fabsf(w.target) < 1.0f) {
    w.integ = 0;
    w.prevErr = 0;
    w.pwm = 0;
    driveMotor(w, 0);
    return;
  }
 
  float err = w.target - w.rpm;
  w.integ += Ki * err * dt;
  w.integ = constrain(w.integ, -150.0f, 150.0f);
  float d = (err - w.prevErr) / dt;
  w.prevErr = err;
 
  float out = Kff * w.target + Kp * err + w.integ + Kd * d;
  w.pwm = constrain((int)out, -255, 255);
  driveMotor(w, w.pwm);
 
  // Banh quay nguoc voi muc tieu > 1s -> nhieu kha nang sai dau encoder -> dung (loop() se bao)
  if (w.target * w.rpm < 0 && fabsf(w.rpm) > 20.0f) {
    if (++w.badCount >= 20) w.fault = true;
  } else {
    w.badCount = 0;
  }
}
 
// Tich phan odom (chay trong task dieu khien, ngay sau khi doc encoder)
void integrateOdom(float dt) {
  if (resetOdomReq) {
    odomX = 0; odomY = 0; odomTheta = 0;
    resetOdomReq = false;
  }
 
  int64_t dTicksL = L.prevTicks - lastOdomTicksL;
  int64_t dTicksR = R.prevTicks - lastOdomTicksR;
  lastOdomTicksL = L.prevTicks;
  lastOdomTicksR = R.prevTicks;
 
  double distL = (double)dTicksL * METERS_PER_TICK;
  double distR = (double)dTicksR * METERS_PER_TICK;
  double dCenter = (distL + distR) * 0.5;
  double dTheta  = (distR - distL) / WHEEL_BASE;
 
  double midTheta = odomTheta + dTheta * 0.5;
  odomX += dCenter * cos(midTheta);
  odomY += dCenter * sin(midTheta);
  odomTheta += dTheta;
  while (odomTheta > M_PI)  odomTheta -= 2.0 * M_PI;
  while (odomTheta < -M_PI) odomTheta += 2.0 * M_PI;
 
  portENTER_CRITICAL(&odomMux);
  snap.x = odomX;
  snap.y = odomY;
  snap.theta = odomTheta;
  snap.vx = (float)(dCenter / dt);
  snap.vth = (float)(dTheta / dt);
  snap.sampleMs = millis();
  snap.fresh = true;
  portEXIT_CRITICAL(&odomMux);
}
 
// ---------- TASK DIEU KHIEN (core 1, uu tien cao): PID + odom, khong bi publish chan ----------
void controlTask(void*) {
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t lastUs = micros();
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(CONTROL_MS));
    uint32_t nowUs = micros();
    float dt = (uint32_t)(nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    if (dt < 0.005f) continue;
 
    xSemaphoreTake(ctrlMutex, portMAX_DELAY);
    updateWheel(L, dt);
    updateWheel(R, dt);
    xSemaphoreGive(ctrlMutex);
 
    integrateOdom(dt);
  }
}
 
// Dung motor an toan roi khoi dong lai (mat agent / publish loi lien tuc)
void safeRestart(const char* why) {
  Serial.printf("[RESTART] %s\n", why);
  xSemaphoreTake(ctrlMutex, portMAX_DELAY);   // khong tra lai -> task dieu khien dung han
  driveMotor(L, 0);
  driveMotor(R, 0);
  delay(50);
  ESP.restart();
}
 
void initOdomMsg() {
  odom_msg.header.frame_id.data = odom_frame_id;
  odom_msg.header.frame_id.size = strlen(odom_frame_id);
  odom_msg.header.frame_id.capacity = sizeof(odom_frame_id);
 
  odom_msg.child_frame_id.data = child_frame_id;
  odom_msg.child_frame_id.size = strlen(child_frame_id);
  odom_msg.child_frame_id.capacity = sizeof(child_frame_id);
 
  for (int i = 0; i < 36; i++) {
    odom_msg.pose.covariance[i] = 0.0;
    odom_msg.twist.covariance[i] = 0.0;
  }
  odom_msg.pose.covariance[0]  = 0.001;
  odom_msg.pose.covariance[7]  = 0.001;
  odom_msg.pose.covariance[14] = 1e6;
  odom_msg.pose.covariance[21] = 1e6;
  odom_msg.pose.covariance[28] = 1e6;
  odom_msg.pose.covariance[35] = 0.01;
 
  odom_msg.twist.covariance[0]  = 0.001;
  odom_msg.twist.covariance[7]  = 1e6;
  odom_msg.twist.covariance[14] = 1e6;
  odom_msg.twist.covariance[21] = 1e6;
  odom_msg.twist.covariance[28] = 1e6;
  odom_msg.twist.covariance[35] = 0.01;
}
 
// Publish ban odom moi nhat (chay trong loop(); co the bi chan boi Wi-Fi nhung khong anh huong PID)
void publishOdomIfReady() {
  OdomSnap s;
  bool fresh;
  portENTER_CRITICAL(&odomMux);
  fresh = snap.fresh;
  s = snap;
  snap.fresh = false;
  portEXIT_CRITICAL(&odomMux);
  if (!fresh) return;
 
  // Timestamp = thoi diem DOC ENCODER, theo gio epoch cua PC
  int64_t epoch = rmw_uros_epoch_nanos();
  int64_t age_ns = (int64_t)(uint32_t)(millis() - s.sampleMs) * 1000000LL;
  int64_t stamp_ns = (epoch > 0) ? (epoch - age_ns) : ((int64_t)s.sampleMs * 1000000LL);
  odom_msg.header.stamp.sec = (int32_t)(stamp_ns / 1000000000LL);
  odom_msg.header.stamp.nanosec = (uint32_t)(stamp_ns % 1000000000LL);
 
  odom_msg.pose.pose.position.x = s.x;
  odom_msg.pose.pose.position.y = s.y;
  odom_msg.pose.pose.position.z = 0.0;
  odom_msg.pose.pose.orientation.x = 0.0;
  odom_msg.pose.pose.orientation.y = 0.0;
  odom_msg.pose.pose.orientation.z = sin(s.theta * 0.5);
  odom_msg.pose.pose.orientation.w = cos(s.theta * 0.5);
 
  odom_msg.twist.twist.linear.x = s.vx;
  odom_msg.twist.twist.linear.y = 0.0;
  odom_msg.twist.twist.linear.z = 0.0;
  odom_msg.twist.twist.angular.x = 0.0;
  odom_msg.twist.twist.angular.y = 0.0;
  odom_msg.twist.twist.angular.z = s.vth;
 
  rcl_ret_t rc = rcl_publish(&odom_pub, &odom_msg, NULL);
  if (rc == RCL_RET_OK) {
    pubFailCount = 0;
  } else if (++pubFailCount >= 10) {
    safeRestart("publish /odom loi lien tuc");
  }
  shown = s;
}
 
// Lenh Serial (Enter): v100 | l100 | r100 | s | z (reset odom) | p0.5 | i2 | d0
void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim();
  if (s.length() == 0) return;
  char c = tolower(s[0]);
  float v = s.substring(1).toFloat();
  switch (c) {
    case 'v': setTargetSafe(L, v); setTargetSafe(R, v); break;
    case 'l': setTargetSafe(L, v); break;
    case 'r': setTargetSafe(R, v); break;
    case 's': setTargetSafe(L, 0); setTargetSafe(R, 0); break;
    case 'p': Kp = v; break;
    case 'i': Ki = v; break;
    case 'd': Kd = v; break;
    case 'z': resetOdomReq = true; Serial.println("# Reset odom = (0, 0, 0)"); return;
    default: Serial.println("Lenh: v<rpm> l<rpm> r<rpm> s z p<Kp> i<Ki> d<Kd>"); return;
  }
  Serial.printf("# tgtL=%.0f tgtR=%.0f Kp=%.3f Ki=%.3f Kd=%.3f\n", L.target, R.target, Kp, Ki, Kd);
}
 
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  ctrlMutex = xSemaphoreCreateMutex();
 
  // 1. Dong co & encoder (phanh dung yen trong luc cho Wi-Fi)
  L.in1 = MOT_L_IN1; L.in2 = MOT_L_IN2; L.dir = DIR_L; L.encSign = ENC_SIGN_L;
  R.in1 = MOT_R_IN1; R.in2 = MOT_R_IN2; R.dir = DIR_R; R.encSign = ENC_SIGN_R;
 
  pwmAttach(L.in1); pwmAttach(L.in2);
  pwmAttach(R.in1); pwmAttach(R.in2);
  driveMotor(L, 0);
  driveMotor(R, 0);
 
  ESP32Encoder::useInternalWeakPullResistors = puType::none;
  L.enc.attachFullQuad(ENC_L_A, ENC_L_B);
  R.enc.attachFullQuad(ENC_R_A, ENC_R_B);
  L.enc.setFilter(1023);
  R.enc.setFilter(1023);
 
  setTarget(L, 0.0f);   // mac dinh DUNG YEN, dung lenh v<rpm> de chay
  setTarget(R, 0.0f);
 
  // 2. Wi-Fi & micro-ROS
  Serial.printf("Dang ket noi Wi-Fi '%s' ", ssid);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.print("\nIP ESP32: ");
  Serial.println(WiFi.localIP());
 
  set_microros_wifi_transports(ssid, password, agent_ip, agent_port);
  WiFi.setSleep(false);
  while (rmw_uros_ping_agent(1000, 3) != RMW_RET_OK) {
    Serial.println("[CHO AGENT] Chua thay micro_ros_agent...");
    delay(1000);
  }
  Serial.println("[OK AGENT]");
 
  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "motor_odom_node", "", &support);
  rclc_publisher_init_default(
    &odom_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
    "/odom");   // giu RELIABLE: message > MTU 512 byte
 
  rmw_uros_sync_session(1000);
  lastSyncMs = lastPingMs = millis();
  initOdomMsg();
  rclc_executor_init(&executor, &support.context, 1, &allocator);
 
  // 3. Bat dau dieu khien: zero encoder/odom roi chay task
  L.enc.clearCount();
  R.enc.clearCount();
  L.prevTicks = 0; R.prevTicks = 0;
  lastOdomTicksL = 0; lastOdomTicksR = 0;
  xTaskCreatePinnedToCore(controlTask, "ctrl", 6144, NULL, 3, NULL, 1);
 
  Serial.println("San sang. /odom 20Hz. Lenh: v<rpm> l<rpm> r<rpm> s z p i d");
}
 
void loop() {
  handleSerial();
  publishOdomIfReady();
 
  unsigned long now = millis();
 
  // Dong bo gio moi 30s (co the chan loop, nhung khong chan PID)
  if (now - lastSyncMs > 30000) {
    rmw_uros_sync_session(500);
    lastSyncMs = now;
  }
 
  // Kiem tra agent con song moi 3s
  if (now - lastPingMs > 3000) {
    lastPingMs = now;
    if (rmw_uros_ping_agent(200, 1) == RMW_RET_OK) {
      pingFailCount = 0;
    } else if (++pingFailCount >= 3) {
      safeRestart("mat ket noi micro-ROS agent");
    }
  }
 
  // Bao loi encoder sai dau (1 lan moi su kien)
  static bool repL = false, repR = false;
  if (L.fault && !repL) { Serial.println("[LOI] Banh TRAI quay nguoc muc tieu -> doi ENC_SIGN_L hoac DIR_L. Da dung."); repL = true; }
  if (!L.fault) repL = false;
  if (R.fault && !repR) { Serial.println("[LOI] Banh PHAI quay nguoc muc tieu -> doi ENC_SIGN_R hoac DIR_R. Da dung."); repR = true; }
  if (!R.fault) repR = false;
 
  if (now - lastPrintMs >= 100) {
    lastPrintMs = now;
    Serial.printf("rpmL:%.1f rpmR:%.1f | Odom X:%.3fm Y:%.3fm Yaw:%.1fdeg\n",
                  L.rpm, R.rpm, shown.x, shown.y, shown.theta * 180.0 / M_PI);
  }
 
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));
  delay(1);
}
 