// 1
#include <Arduino.h>
#include <WiFi.h>
#include <math.h>
#include <micro_ros_arduino.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/laser_scan.h>

#define SCAN_POINTS 360

rcl_publisher_t publisher;
sensor_msgs__msg__LaserScan scan_msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

// Cấu hình Wi-Fi & IP máy tính Ubuntu chạy Agent
char ssid[] = "YOUR_WIFI_SSID";
char password[] = "YOUR_WIFI_PASSWORD";
char agent_ip[] = "192.168.1.100";  // Đổi thành IP máy tính Ubuntu của bạn
size_t agent_port = 8888;

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n--- DANG KHOI DONG HE THONG ---");

  // 1. KET NOI VA KIEM TRA TRANG THAI WI-FI
  Serial.printf("Dang ket noi den Wi-Fi: %s", ssid);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\n[OK] Da ket noi Wi-Fi thanh cong!");
  Serial.print("Dia chi IP cua ESP32: ");
  Serial.println(WiFi.localIP());

  // 2. CAU HINH TRANSPORT MICRO-ROS QUA WI-FI
  set_microros_wifi_transports(ssid, password, agent_ip, agent_port);

  // 3. PING KIEM TRA AGENT TREN MAY TINH UBUNTU
  Serial.printf("Dang tim micro-ROS Agent tai %s:%d ...\n", agent_ip, agent_port);
  while (rmw_uros_ping_agent(1000, 3) != RMW_RET_OK) {
    Serial.println("[CHO] Khong thay Agent! Ban da chay lenh 'ros2 run micro_ros_agent...' tren Ubuntu chua?");
    delay(2000);
  }
  Serial.println("[OK] Da ket noi thanh cong voi micro-ROS Agent tren Ubuntu!");

  // 4. KHOI TAO NODE VA PUBLISHER
  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "fake_lidar_node", "", &support);

  rclc_publisher_init_default(
    &publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
    "/scan"
  );

  // 5. CAP PHAT BO NHO MANG RANGES
  scan_msg.ranges.data = (float*) malloc(SCAN_POINTS * sizeof(float));
  scan_msg.ranges.size = SCAN_POINTS;
  scan_msg.ranges.capacity = SCAN_POINTS;

  // 6. CAU HINH THONG SO LASERSCAN
  scan_msg.header.frame_id.data = (char*)"laser_frame";
  scan_msg.header.frame_id.size = strlen(scan_msg.header.frame_id.data);
  scan_msg.header.frame_id.capacity = scan_msg.header.frame_id.size + 1;
  scan_msg.angle_min = 0.0;
  scan_msg.angle_max = 2.0 * M_PI;
  scan_msg.angle_increment = (2.0 * M_PI) / SCAN_POINTS;
  scan_msg.range_min = 0.1;
  scan_msg.range_max = 10.0;

  rclc_executor_init(&executor, &support.context, 1, &allocator);
  Serial.println("[READY] Bat dau ban du lieu /scan len ROS 2!\n");
}

void loop() {
  // Tao du lieu gia lap
  for (int i = 0; i < SCAN_POINTS; i++) {
    scan_msg.ranges.data[i] = 1.5 + 0.2 * sin(i * M_PI / 45.0);
  }

  // Publish len ROS 2 va kiem tra loi gui
  rcl_ret_t rc = rcl_publish(&publisher, &scan_msg, NULL);
  if (rc == RCL_RET_OK) {
    // In dau cham "." moi lan gui thanh cong de biet he thong van dang truyen binh thuong
    Serial.print(".");
  } else {
    Serial.println("\n[CANH BAO] Gui goi tin /scan that bai!");
  }

  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
  delay(100); // 10Hz
}