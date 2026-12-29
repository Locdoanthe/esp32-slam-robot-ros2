# Hướng Dẫn Vận Hành Robot SLAM & Navigation ESP32 (`xeslam_robot`)

Tài liệu hướng dẫn nhanh từ lúc bật xe, điều khiển/cấu hình qua Web, nạp OTA không dây cho tới chạy **vẽ bản đồ SLAM (tự động lưu)** và **tự hành Navigation (Nav2)** trên Ubuntu (ROS 2 Humble).

---

## 1. Cấu trúc thư mục chính của dự án
- `slam_robot_firmware/` — Toàn bộ mã nguồn Firmware ESP32 (PlatformIO, 2 Core, micro-ROS Wi-Fi, PID, Web Config/Teleop/OTA, TFT Dashboard).
- `xeslam_ros2/` — Bộ chạy ROS 2 trên Ubuntu:
  - `start_mapping.sh` (`launch/mapping.launch.py`) — Chạy vẽ bản đồ SLAM + **tự động lưu map**.
  - `start_navigation.sh` (`launch/navigation.launch.py`) — Chạy tự hành né vật cản Nav2 trên bản đồ đã lưu.
  - `maps/` — Thư mục chứa bản đồ tự động lưu (`my_map.yaml` + `my_map.pgm`).
- `ros2_urdf/` — Mô hình 3D cơ khí chuẩn `xeslam.urdf` và cấu hình lọc `ekf.yaml`.
- `SPEC.md` — Tài liệu chốt thông số phần cứng, sơ đồ chân ESP32 & đặc tả hệ thống.

---

## 2. Chuẩn bị & Bật nguồn Robot
1. **Kiểm tra giắc cắm:** Đảm bảo giắc **YDLIDAR X2** trên nắp xe đã cắm chắc chắn.
2. **Đặt xe xuống sàn phẳng & Bật công tắc nguồn pin 12V:**
   - Giữ xe đứng yên khoảng **~2 giây đầu** lúc mới bật nguồn (để nếu có gắn IMU thì tự lấy chuẩn Gyro).
   - Quan sát màn hình **TFT 2.8"** trước mũi xe:
     - Dòng đầu hiện **`IP: 192.168.x.x`** (ví dụ `192.168.11.103`) + **`% Pin`** (cảnh báo khi `≤ 15%`).
     - Dòng `LIDAR: OK (7.x Hz)` và đĩa LiDAR quay đều.
     - Dòng `AGENT: RETRY ...` là bình thường khi chưa bật lệnh ROS 2 trên máy tính.

> **Khi mang xe sang mạng Wi-Fi mới:**
> Nếu sau `15 giây` không tìm thấy Wi-Fi cũ, ESP32 tự phát Wi-Fi **`SLAM_ROBOT_SETUP`**. Mày chỉ cần dùng điện thoại hoặc laptop bắt vào Wi-Fi **`SLAM_ROBOT_SETUP`**, trang cấu hình sẽ **tự động bung lên** để chọn Wi-Fi mới + điền IP máy Ubuntu rồi bấm Lưu!

---

## 3. Trang Web Điều Khiển, Giám Sát & Nạp OTA (Không cần cắm USB)
Mở trình duyệt trên **điện thoại** hoặc **PC** cùng mạng Wi-Fi, truy cập địa chỉ IP hiện trên màn TFT của xe (ví dụ `http://192.168.11.103` hoặc `http://slamrobot.local`):

- **Điều khiển xe trực tiếp:**
  - **Điện thoại:** Chạm giữ 4 nút **`▲ ▼ ◀ ▶`** (nhả tay là phanh đứng ngay, nút đỏ **`■`** phanh khẩn cấp).
  - **Laptop/PC:** Bấm giữ phím **`W A S D`** hoặc **4 phím mũi tên**, phím **`Space`** để phanh.
  - Có 2 thanh trượt chỉnh tốc độ thẳng (`0.05 – 0.36 m/s`) và tốc độ xoay.
- **Theo dõi trực tiếp (2 Hz):** Pin 3S (`V / A / W / %`), tốc độ `RPM / PWM / Ticks` 2 bánh, tọa độ `Odom`, `Accel / Gyro` của IMU, nút **Quét I2C (27/14)**, và **Radar LiDAR 2D** vẽ trực tiếp vật cản quanh xe.
- **Kiểm tra IP máy Ubuntu (`Ubuntu Agent IP`):**
  - Nếu router Wi-Fi đổi IP của laptop Ubuntu (xem IP laptop in ra ngay đầu terminal khi chạy `./start_mapping.sh`), chỉ cần điền IP mới vào ô **Ubuntu Agent IP** trên Web rồi bấm **Lưu Wi-Fi & Kết nối lại**.
- **Nạp Firmware không dây (Web OTA):**
  - Khi cần cập nhật code ESP32, build trong `slam_robot_firmware` rồi kéo file:
    `slam_robot_firmware/.pio/build/esp32doit-devkit-v1/firmware.bin`
    vào mục **Nạp Firmware Web OTA (.bin)** trên Web → bấm **Nạp Firmware OTA** (xe tự phanh, tự ngắt LiDAR/ROS, nạp trong ~10 giây rồi tự khởi động lại).

---

## 4. Bước 1 — Chạy Vẽ Bản Đồ (SLAM) & Tự Động Lưu Map

Mở Terminal trên Ubuntu và chạy đúng **1 lệnh**:
```bash
cd xeslam_ros2
./start_mapping.sh
```

### Quy trình quét phòng:
1. Sau `2–3 giây`, màn hình TFT trên xe sẽ chuyển sang **`AGENT: OK | TX ACTIVE`**, và cửa sổ **RViz2** trên Ubuntu sẽ hiện mô hình xe 3D + các chấm đỏ LiDAR + nền bản đồ xám/trắng.
2. **Kiểm tra hướng LiDAR (chỉ cần kiểm tra đúng 1 lần đầu tiên):**
   - Đứng chắn trước **mặt màn hình LCD (đầu xe `+X`)**.
   - Nếu chùm chấm đỏ trên RViz2 hiện ở **phía trước đầu xe** → Chuẩn 100%!
   - Nếu bị ngược ra phía sau đuôi xe → mở `ros2_urdf/xeslam.urdf`, sửa dòng `<origin xyz="0.0681 0.0 0.1190" rpy="0.0 0.0 0.0"/>` của `laser_joint` thành `rpy="0.0 0.0 3.14159265"`.
3. Mở trang Web của xe trên điện thoại (để tốc độ khoảng `0.15 – 0.22 m/s`), lái xe đi từ từ quanh phòng cho bản đồ vẽ rõ kín các bức tường và vật cản.
4. **Kết thúc & Lưu bản đồ (KHÔNG cần gõ lệnh):**
   - Trong lúc chạy, bản đồ đã được tự động lưu ngầm mỗi `8 giây`.
   - Khi thấy bản đồ trên RViz2 đã đẹp, mày chỉ cần **bấm dấu `[X]` đóng cửa sổ RViz2** (hoặc bấm `Ctrl+C` trong terminal).
   - Hệ thống sẽ **tự động lưu bản đồ cuối cùng** vào `xeslam_ros2/maps/my_map.yaml` (+ `my_map.pgm`) và tự tắt sạch mọi tiến trình!

*(Mẹo: Nếu muốn lưu bản đồ theo tên phòng riêng, chạy: `./start_mapping.sh map_name:=phong_khach`)*

---

## 5. Bước 2 — Chạy Tự Hành Tránh Vật Cản (Navigation / Nav2)

Sau khi đã có bản đồ từ Bước 1, mở Terminal và chạy đúng **1 lệnh**:
```bash
cd xeslam_ros2
./start_navigation.sh
```
*(Nếu muốn mở bản đồ tên riêng đã lưu: `./start_navigation.sh phong_khach`)*

### Thao tác trên cửa sổ RViz2 khi chạy Navigation:
1. **Đặt vị trí ban đầu của xe trên bản đồ (`2D Pose Estimate`):**
   - Nếu mày đặt xe ngay tại chỗ xuất phát lúc vẽ map `(0, 0)`, xe sẽ hiện sẵn đúng chỗ.
   - Nếu đặt xe ở vị trí khác trong phòng: bấm nút **`2D Pose Estimate`** trên thanh công cụ trên cùng của RViz2 → nhấn chuột tại vị trí của xe trên bản đồ rồi **kéo mũi tên theo hướng mặt màn hình LCD đang nhìn** → thả chuột sao cho các chấm laser khớp khít vào tường bản đồ.
2. **Ra lệnh tự hành tới đích (`Nav2 Goal`):**
   - Bấm nút **`Nav2 Goal`** trên thanh công cụ RViz2 → nhấn và kéo mũi tên tại điểm đích muốn xe đi tới.
   - Xe sẽ tự vạch đường đi, tự tránh vật cản phát sinh trên đường và dừng đúng hướng tại điểm đích!
   - *(Lưu ý: Trong lúc xe đang tự chạy, nếu cần dừng gấp mày có thể bấm ngay nút đỏ **`■`** hoặc giữ phím lái trên trang Web là sẽ ưu tiên đè lệnh ngay).*
3. **Tắt hệ thống:** Bấm dấu **`[X]` đóng cửa sổ RViz2** là toàn bộ Nav2 và `micro_ros_agent` tự đóng sạch.

---

## 6. Nâng cấp sau này (IMU & Tay cầm RC SBUS)

### 6.1. Khi hàn/cắm chắc lại module IMU (`MPU6500`)
1. Đấu 4 dây: `VCC → 3.3V`, `GND → GND`, `SDA → GPIO27`, `SCL → GPIO14`. Mở trang Web bấm **Quét I2C (27/14)** thấy `0x68 (MPU)` và `IMU: OK 200Hz` là xong phần cứng.
2. Trên Ubuntu, cài gói lọc EKF (1 lần duy nhất):
   ```bash
   sudo apt install ros-humble-robot-localization
   ```
3. Khi chạy SLAM hoặc Navigation, thêm `use_ekf:=true`:
   ```bash
   ./start_mapping.sh use_ekf:=true
   ./start_navigation.sh use_ekf:=true
   ```

### 6.2. Khi có Tay cầm TX & Mạch thu RC (`RX.pdf`)
1. Nối chân **`SBUS2`** (tín hiệu đã qua transistor đảo trên mạch `RX.pdf`) vào chân **`GPIO16 (RX2)`** của ESP32 (nhớ nối chung `GND` và cấp `5V` cho mạch RX).
2. Mở trang Web của xe → mục **Tay cầm SBUS (GPIO16)**:
   - Chọn **Kích hoạt SBUS = Bật**.
   - Xem dãy số `SBUS CH1..8` nhảy trực tiếp trên Web khi gạt từng cần/công tắc để điền đúng số kênh (**CH Tiến/Lùi**, **CH Rẽ**, **CH Ga giới hạn tốc độ TX**, **CH Công tắc 3 nấc Mode**) rồi bấm **Lưu cấu hình SBUS**.

---

## 7. Xử lý nhanh các tình huống thường gặp

| Hiện tượng | Nguyên nhân & Cách xử lý nhanh |
|---|---|
| Màn TFT báo `AGENT: RETRY` mãi không sang `OK` | Kiểm tra IP Ubuntu in ở đầu terminal (`192.168.x.x`) xem có trùng với ô **Ubuntu Agent IP** trên trang Web của xe không. Nếu lệch, sửa trên Web rồi bấm Lưu. Nếu Ubuntu bật tường lửa `ufw`, mở cổng UDP: `sudo ufw allow 8888/udp`. |
| Màn TFT / Web báo `LIDAR: NO SIGNAL` | Kiểm tra giắc 5V + dây `TX → GPIO4`, `PWM → GPIO17`, `EN → GPIO13` của YDLIDAR X2 trên nắp xe và đảm bảo công tắc pin 12V đã bật. |
| Bấm nút lái trên Web mà xe không nhúc nhích | Kiểm tra trên Web xem **Mode** có đang ở `TX MANUAL` không → bấm nút **`PC AUTO`** (hoặc **`HYBRID`**) ở khung Trạng thái. Kiểm tra pin 12V đã bật chưa (`volt > 10V`). |
| Bản đồ SLAM bị lệch khi xoay quá nhanh | Giảm thanh trượt **Tốc độ xoay** trên Web xuống khoảng `0.7 – 1.0 rad/s` khi lái quét bản đồ để LiDAR `7–10 Hz` ghép khung hình mượt nhất. |
