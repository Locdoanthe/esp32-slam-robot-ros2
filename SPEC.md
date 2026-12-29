# Đặc tả Chức năng & Kiến trúc Hệ thống — 2WD SLAM Robot ESP32 (`xeslam_robot`)

> Tài liệu chốt chuẩn chức năng giữa phần cứng, firmware ESP32 (micro-ROS) và hệ thống ROS 2 trên PC Ubuntu.
> **Trạng thái:** Đã chốt Specs Firmware ESP32 — Sẵn sàng triển khai code.

---

## 1. Tổng quan Kiến trúc Hệ thống
- **Loại robot:** Xe 2 bánh vi sai chủ động phía sau (`2WD Differential Drive`) + 1 bánh bi xoay `CY-15A` phía trước.
- **Bộ điều khiển trên xe:** 1× **ESP32 DOIT DevKit V1** (PlatformIO, Arduino framework, FreeRTOS 2 Core).
- **Giao tiếp với PC Ubuntu:** **micro-ROS qua Wi-Fi UDP** (ROS 2 Humble).
- **Phân công xử lý:**
  - **ESP32:** Đọc cảm biến (LiDAR, IMU, Encoder, INA219), nhận điều khiển (ROS 2 `/cmd_vel` + tay cầm RC SBUS), điều khiển vòng kín PID 2 bánh, tính Odometry, hiển thị Dashboard TFT 2.8", chạy Web Config + Captive Portal + Web OTA.
  - **PC Ubuntu (làm sau khi chốt firmware ESP32):** Chạy `micro_ros_agent`, `robot_state_publisher` (`xeslam.urdf`), `robot_localization` (`ekf.yaml`), `slam_toolbox` và `Nav2`.

---

## 2. Thông số Phần cứng & Sơ đồ Chân (Pinout chuẩn)

### 2.1. Thông số cơ khí & nguồn (theo `ros2_urdf/robot_specs_notes.md` & `ros2_urdf/xeslam.urdf`)
- **Động cơ:** 2× `JGB37-520` DC 12V, `110 RPM` không tải / `85 RPM` có tải định mức, hộp số `1:90`.
- **Encoder:** `11 PPR` trục rotor → Đọc Full-Quad (×4) = **`3960` ticks/vòng bánh xe** *(có thể chỉnh trực tiếp trên Web Server và lưu vào Flash)*.
- **Bán kính bánh xe (`wheel_radius`):** `R = 0.0325 m` (đường kính `65.0 mm`).
- **Khoảng cách tâm 2 bánh (`wheel_separation`):** `L = 0.1796 m`.
- **Driver động cơ:** 2× `DRV8870DDAR` (`VREF = 3.3V`, `R_isen = 0.25Ω`, dòng giới hạn phần cứng ~`1.32A`/kênh).
- **Nguồn:** Pin **3S 18650** (`9.6V – 12.6V`, cảnh báo pin yếu ở `≤ 15%` / `< 10.2V`) + BMS `HW-375` + Buck `5V` + LDO `AMS1117-3.3V`. *(Jack DC đã sửa phân cực ngoài thực tế).*

### 2.2. Bảng gán chân ESP32 DOIT DevKit V1
| Khối | Chức năng / Tín hiệu | Chân ESP32 | Ghi chú |
|---|---|---|---|
| **Motor Trái** | `IN1_LEFT` / `IN2_LEFT` | `GPIO32` / `GPIO33` | PWM 20 kHz, Slow Decay (`DRV8870` `U2`), có cờ đảo chiều lưu NVS |
| **Encoder Trái** | `ENC_A_LEFT` / `ENC_B_LEFT` | `GPIO36 (VP)` / `GPIO39 (VN)` | Input-only, pull-up ngoài `9.1kΩ` lên `3.3V`, PCNT Full-Quad |
| **Motor Phải** | `IN1_RIGHT` / `IN2_RIGHT` | `GPIO26` / `GPIO25` | PWM 20 kHz, Slow Decay (`DRV8870` `U3`), có cờ đảo chiều lưu NVS |
| **Encoder Phải** | `ENC_A_RIGHT` / `ENC_B_RIGHT` | `GPIO34` / `GPIO35` | Input-only, pull-up ngoài `9.1kΩ` lên `3.3V`, PCNT Full-Quad |
| **I2C Chung** | `SDA` / `SCL` | `GPIO27` / `GPIO14` | `400 kHz`: **`INA219`** (`0x40`) + **`MPU6500`** (`0x68`, `WHO_AM_I=0x70`) |
| **YDLIDAR X2** | `LIDAR_TX` → ESP RX | `GPIO4` | UART2 RX, `115200 8N1`, RX buffer 4096 byte |
| **YDLIDAR X2** | `LIDAR_PWM` / `LIDAR_EN` | `GPIO17 (TX2)` / `GPIO13` | Điều khiển motor quay qua MOSFET `Q1 (SI2302)` |
| **Mạch thu RC** | `SBUS2` (đã đảo từ `RX.pdf`) | `GPIO16 (RX2)` | **UART1 RX**, `100000 baud, 8E2, rx_invert = true` (câu dây ngoài) |
| **TFT 2.8" ST7789** | `MOSI / SCK / MISO` | `GPIO23 / GPIO18 / GPIO19` | SPI cứng (VSPI), 320×240 ngang |
| **TFT 2.8" ST7789** | `CS / RST / DC` | `GPIO5 / GPIO21 / GPIO22` | Điều khiển màn hình Dashboard |

> [!NOTE]
> **Ghi chú nhắc việc sau (TX / RX SBUS):**
> - Hiện tại **chưa có tay cầm TX**, nên hệ thống sẽ ưu tiên chạy tạo map & Navigation trước (mặc định khởi động vào **`MODE 1: PC SLAM AUTO`**).
> - Firmware vẫn viết sẵn hoàn chỉnh module đọc **SBUS trên `GPIO16`** + bộ cấu hình map kênh (để sẵn trong `config.h` / Web Config). Khi nào có tay cầm TX, chỉ cần điền thứ tự kênh (tiến/lùi, rẽ trái/phải, kênh ga speed-limit, công tắc 3 nấc chuyển mode) là dùng ngay.

---

## 3. Chế độ Điều khiển, Ưu tiên & Reconnect

### 3.1. Ba chế độ vận hành
| Mode | Tên hiển thị | Quyền điều khiển motor | Hành vi Wi-Fi / micro-ROS khi mất kết nối |
|---|---|---|---|
| **1** | `PC SLAM AUTO` | Nhận `/cmd_vel` từ ROS 2, **khóa tay cầm TX** | Tự động reconnect ngầm (Wi-Fi & Agent) |
| **2** | `HYBRID PC+TX` | **Ưu tiên lệnh di chuyển từ TX** (gạt cần đè `/cmd_vel` ngay; thả cần về giữa sau `~0.5–1s` trả lại PC). **Kênh ga (chỉnh tốc độ tối đa)** cập nhật tự động nhưng **chỉ giới hạn tốc độ khi lái bằng TX (Cách A)** — lúc chạy theo `/cmd_vel` của PC thì giữ đúng 100% tốc độ PC yêu cầu | Vẫn lái bằng TX bình thường **song song** với việc Core 0 tự động reconnect Wi-Fi / Agent ở nền (không chặn điều khiển, không tự restart) |
| **3** | `TX MANUAL` | Lái hoàn toàn bằng tay cầm TX | Nếu **đang kết nối** thì vẫn đẩy `/scan`, `/odom`, `/imu/data_raw` lên PC để lái tay tạo map; nếu **mất kết nối** thì chuyển sang `STANDBY`, **KHÔNG tự động kết nối lại** cho tới khi đổi sang Mode 1 hoặc 2 |

### 3.2. An toàn (Failsafe)
- **Mất tín hiệu điều khiển:** Mất `/cmd_vel` (khi đang chạy theo PC) hoặc mất khung SBUS / cờ failsafe từ RX (khi đang lái TX) quá **`1.0 s`** → tự động phanh dừng 2 bánh (`target_rpm = 0`).
- **Lỗi Encoder:** Bánh quay ngược chiều mục tiêu liên tục > `1.0 s` → dừng motor an toàn & báo lỗi lên màn TFT + `/robot_status`.
- **Pin yếu (3S):** Khi `≤ 15%` (hoặc `< 10.2V`) → **chỉ cảnh báo** (nhấp nháy trên màn TFT + báo trên `/battery_state`), **không** tự cắt motor hay LiDAR.

---

## 4. Giao tiếp ROS 2 (micro-ROS qua Wi-Fi UDP)

Đồng bộ tên topic & frame 100% với `ros2_urdf/xeslam.urdf` và `ros2_urdf/ekf.yaml`:

### 4.1. Topics ESP32 Publish (ESP32 → PC)
| Topic | Kiểu Message | Tần số | QoS | Frame / Ghi chú |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | ~7 Hz | Reliable | `frame_id = "laser_frame"`, 360 điểm, lật CCW, sync epoch PC |
| `/odom` | `nav_msgs/Odometry` | 25–30 Hz | Reliable | `frame_id = "odom"`, `child_frame_id = "base_footprint"`, **KHÔNG phát TF** (nhường cho `ekf_node`) |
| `/imu/data_raw` | `sensor_msgs/Imu` | 50 Hz | Best-Effort | `frame_id = "imu_link"`, gửi dữ liệu **thô theo trục chip** (SI, `Z ≈ -9.81 m/s²` khi đứng yên vì lật úp), chỉ calibrate gyro bias |
| `/battery_state` | `sensor_msgs/BatteryState` | 1 Hz | Best-Effort | Điện áp (`V`), dòng (`A`), phần trăm (`0.0–1.0`), trạng thái pin yếu |
| `/robot_status` | `std_msgs/String` | 1–2 Hz | Best-Effort | Chuỗi trạng thái gọn (Mode, Wi-Fi RSSI, LiDAR Hz, IMU/ENC/TX health) |

### 4.2. Topics ESP32 Subscribe (PC → ESP32)
| Topic | Kiểu Message | Chức năng |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Lệnh vận tốc tuyến tính `linear.x` (m/s) & góc `angular.z` (rad/s) |
| `/lidar_enable` | `std_msgs/Bool` | Bật / tắt motor quay `YDLIDAR X2` từ xa |
| `/reset_odom` | `std_msgs/Bool` | Reset tọa độ Odometry `(x, y, theta)` về `(0, 0, 0)` |
| `/set_mode` | `std_msgs/UInt8` | Đổi chế độ lái (`1=AUTO`, `2=HYBRID`, `3=MANUAL`) từ PC (rất tiện khi chưa có TX) |
| `/ota_enable` | `std_msgs/Bool` | (Tùy chọn) Bật chế độ sẵn sàng nạp OTA / tạm dừng micro-ROS |

---

## 5. Kiến trúc Phần mềm 2 Core trên ESP32
- **Core 1 (Real-Time Control — ưu tiên cao, không bao giờ bị block bởi mạng/SPI):**
  - Đọc Encoder (PCNT) + PID + Feedforward 2 bánh (`50 Hz` hoặc `20 Hz` cố định).
  - Tích phân Odometry vi sai → ghi vào snapshot được bảo vệ bằng spinlock.
  - Đọc IMU `MPU6500` (`200 Hz` lọc DLPF + EMA) → chuẩn bị mẫu `50 Hz`.
  - Đọc SBUS trên UART1 (`GPIO16`) + xử lý trộn lệnh 3 mode + Failsafe `1.0 s`.
- **Core 0 (Mạng, Cảm biến phụ & Giao diện):**
  - Wi-Fi + Captive Portal + Web Server (Config & Web OTA) + mDNS (`slamrobot.local`).
  - State Machine micro-ROS Agent (kết nối / sync thời gian / publish & spin / reconnect theo đúng luật từng mode).
  - Đọc luồng UART2 `YDLIDAR X2` (`GPIO4`).
  - Đọc `INA219` (điện áp, dòng, công suất, % pin 3S) định kỳ ~`2 Hz`.
  - Cập nhật màn hình TFT 2.8" `ST7789` (chỉ vẽ vùng có dữ liệu đổi để chống nháy & tiết kiệm SPI).

---

## 6. Giao diện Màn hình TFT 2.8" (`ST7789` 320×240)
Hiển thị tối đa thông tin trạng thái, chia khối rõ ràng, chỉ vẽ lại vùng thay đổi:
1. **Thanh Header:** Tiêu đề / IP ESP32 (hoặc `AP: SLAM_ROBOT_SETUP` khi đang phát hotspot) + % Pin & icon 4 vạch.
2. **Khối Chế độ & Vận tốc:**
   - Mode hiện tại (`AUTO` / `HYBRID` / `MANUAL`), trạng thái TX (`LOCKED` / `ACTIVE` / `OVERRIDE` / `NO RX`), giới hạn ga TX (`%`).
   - Vận tốc thực tế (`vx m/s`, `w rad/s`) + tốc độ bánh (`L/R RPM`).
   - Tọa độ Odometry (`X`, `Y`, `Yaw°`).
3. **Khối Nguồn (từ `INA219`):** Điện áp (`V`), Dòng điện (`mA`/`A`), Công suất (`W`); nhấp nháy cảnh báo đỏ khi pin `≤ 15%`.
4. **Khối Sức khỏe (Health) + Radar LiDAR:**
   - `WIFI`: SSID + cường độ sóng (`dBm`) / trạng thái AP.
   - `AGENT`: `OK (TX)` / `RETRYING` / `STANDBY` + IP Agent.
   - `LIDAR`: `OK (7.x Hz)` / `OFF` / `NO SIGNAL`.
   - `IMU`: `OK (50 Hz)` / `CALIB` / `I2C ERR`.
   - `ENC`: `L:OK R:OK` (hoặc `ERR`).
   - Radar LiDAR quay hoạt ảnh (đổi xanh/đỏ theo trạng thái LiDAR + IMU).

---

## 7. Web Config, Captive Portal & Web OTA (Lưu Flash NVS)
- **Tự kết nối Wi-Fi khi khởi động:**
  - Nếu kết nối Wi-Fi đã lưu thành công → hiển thị IP trên TFT (và truy cập được qua `http://<IP>` hoặc `http://slamrobot.local`).
  - Nếu **không kết nối được sau ~15 giây** (chưa cài hoặc đổi router mới) → ESP32 tự chuyển sang phát Wi-Fi **`SLAM_ROBOT_SETUP`** kèm **Captive Portal (`DNSServer`)**: điện thoại/PC chọn Wi-Fi này sẽ **tự động bung trang cấu hình**, không cần gõ `192.168.4.1`.
- **Các thông số chỉnh & lưu vào Flash (NVS `Preferences`) trực tiếp trên Web:**
  - Wi-Fi SSID & Password.
  - IP & Port của PC chạy `micro_ros_agent`.
  - Hệ số PID (`Kp`, `Ki`, `Kd`).
  - Thông số cơ khí (`ticks_per_rev`, `wheel_radius`, `wheel_separation`, dấu đảo chiều `DIR_L/R`, `ENC_SIGN_L/R`).
  - Bảng map kênh SBUS (dự phòng cho lúc có TX).
- **Web OTA nạp firmware qua Wi-Fi:**
  - Tích hợp sẵn mục upload file `.bin` ngay trên giao diện Web (dùng bảng phân vùng Flash 4MB tùy chỉnh `2 × OTA` đủ rộng cho `micro_ros_arduino` + `ST7789` + `WebServer`).
  - Khi bắt đầu nạp OTA (hoặc khi bật `/ota_enable` / chưa nối Agent), firmware tự tạm dừng micro-ROS & dừng motor để nạp an toàn, không rớt gói.

---

## 8. Lộ trình triển khai tiếp theo
1. **Bước 1 (Hiện tại):** Xây dựng project PlatformIO firmware tổng hợp cho ESP32 theo đúng `SPEC.md` này, biên dịch sạch & kiểm tra dung lượng Flash/RAM.
2. **Bước 2:** Nạp lên ESP32, test từng khối thực tế trên xe (Web Config + Captive Portal, TFT, INA219, MPU6500, YDLIDAR X2, Encoder/PID/Odom, micro-ROS).
3. **Bước 3:** Xây dựng gói ROS 2 trên PC Ubuntu (`micro_ros_agent` + `robot_state_publisher` + `ekf_node` + `slam_toolbox` + `Nav2`) để lái tạo map & chạy tự hành Navigation.
4. **Bước 4 (Khi có tay cầm TX):** Điền map kênh SBUS cho mạch `RX.pdf` (chân `SBUS2 → GPIO16`) và test đủ 3 mode `AUTO / HYBRID / MANUAL`.
