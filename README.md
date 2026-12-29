# 2WD SLAM & Navigation Robot với ESP32 + micro-ROS (ROS 2 Humble)

Dự án chế tạo **Robot tự hành SLAM 2D & Navigation (Nav2)** chi phí thấp chạy **không cần Raspberry Pi trên xe**: toàn bộ tầng điều khiển động cơ, cảm biến, màn hình trạng thái và giao diện cấu hình chạy trên **1 chip ESP32 DOIT DevKit V1**, truyền dữ liệu không dây qua **Wi-Fi UDP (micro-ROS)** về máy tính Ubuntu (ROS 2 Humble) để vẽ bản đồ (`slam_toolbox`) và tự hành tránh vật cản (`Nav2`).

### Hình ảnh thực tế Robot & Giao diện Web Dashboard
| Robot hoàn thiện thực tế (In 3D + YDLIDAR X2) | Mặt trước màn hình TFT 2.8" Dashboard | Web Dashboard & Radar LiDAR 2D trực tiếp |
| :---: | :---: | :---: |
| ![Robot thực tế góc 3/4](images/real_robot/robot_real_iso.jpg) | ![Mặt trước màn TFT 2.8 inch](images/real_robot/robot_real_front_tft.jpg) | ![Web Dashboard và Radar LiDAR](images/real_robot/web_dashboard_radar.jpg) |

---

## Mục lục
1. [Kiến trúc tổng thể & Nguyên lý hoạt động](#1-kiến-trúc-tổng-thể--nguyên-lý-hoạt-động)
2. [Danh sách linh kiện (BOM) & Thông số cơ khí](#2-danh-sách-linh-kiện-bom--thông-số-cơ-khí)
3. [Thiết kế Cơ khí 3D (CAD / STEP / STL) & Mạch PCB (Altium)](#3-thiết-kế-cơ-khí-3d-cad--step--stl--mạch-pcb-altium)
4. [Sơ đồ nguyên lý & Hướng dẫn đấu nối chi tiết](#4-sơ-đồ-nguyên-lý--hướng-dẫn-đấu-nối-chi-tiết)
5. [Mô tả chi tiết các chức năng](#5-mô-tả-chi-tiết-các-chức-năng)
6. [Cấu trúc thư mục & Code test từng chức năng](#6-cấu-trúc-thư-mục--code-test-từng-chức-năng)
7. [Hướng dẫn cài đặt & Chạy từng bước (từ A → Z)](#7-hướng-dẫn-cài-đặt--chạy-từng-bước-từ-a--z)
8. [Tài liệu tham khảo](#8-tài-liệu-tham-khảo)

---

## 1. Kiến trúc tổng thể & Nguyên lý hoạt động

```mermaid
flowchart LR
    subgraph ROBOT["Trên Robot (ESP32 DOIT DevKit V1 - FreeRTOS 2 Core)"]
        direction TB
        C1["Core 1 (Real-Time)\n- Encoder PCNT Full-Quad\n- PID + Feedforward 50Hz\n- Differential Odometry\n- IMU MPU6500 200Hz\n- SBUS RX + Failsafe 1s"]
        C0["Core 0 (Mạng & Ngoại vi)\n- Wi-Fi STA + Captive Portal AP\n- Web Config / Teleop / Web OTA\n- micro-ROS State Machine\n- YDLIDAR X2 UART2\n- INA219 Power Monitor\n- Màn hình TFT 2.8'' ST7789"]
        C1 <-->|"Spinlock / Mutex"| C0
    end

    subgraph PC["Máy tính Ubuntu (ROS 2 Humble)"]
        direction TB
        AG["micro_ros_agent (UDP 8888)"]
        RSP["robot_state_publisher\n(xeslam.urdf)"]
        TF["odom_to_tf.py\n(hoặc EKF robot_localization)"]
        SLAM["slam_toolbox + auto_map_saver"]
        NAV["Nav2 (AMCL + Planner + Controller)"]
        RVIZ["RViz2"]
        AG --> TF
        AG --> SLAM
        AG --> NAV
        RSP --> SLAM
        RSP --> NAV
        SLAM --> RVIZ
        NAV --> RVIZ
        NAV -->|"/cmd_vel"| AG
    end

    C0 <-->|"Wi-Fi UDP\n/scan /odom /imu/data_raw /battery_state\n/cmd_vel /lidar_enable /set_mode"| AG
```

### Cách thức hoạt động chính
1. **Định vị bánh xe (Odometry) & Điều khiển vòng kín (PID):**
   - ESP32 đọc xung trực tiếp bằng bộ đếm phần cứng **PCNT Full-Quad (×4)** từ 2 động cơ `JGB37-520` (`3960` xung/vòng bánh xe).
   - Vòng lặp `50 Hz` trên **Core 1** quy đổi lệnh `(vx, vyaw)` thành tốc độ `RPM` mục tiêu từng bánh, điều khiển 2 cầu H `DRV8870` bằng **PID + Feedforward** có chống bão hòa tích phân (*conditional anti-windup*) và phanh điện *Slow Decay*.
   - Đồng thời tích phân động học xe vi sai để tính `(x, y, theta, vx, vyaw)` và đẩy lên topic `/odom` (`odom → base_footprint`).
2. **Quét môi trường 2D (LiDAR) & Cảm biến góc quay (IMU):**
   - `YDLIDAR X2` nối thẳng vào `UART2` (`GPIO4`) của ESP32, đóng cắt motor quay qua MOSFET `SI2302` (`GPIO17`), gom đủ 360° lật sang chiều CCW chuẩn ROS 2 và publish `/scan` (~7–10 Hz) kèm timestamp đã đồng bộ với PC.
   - `MPU6500/MPU6050` đấu chung bus `I2C` với `INA219` (được bảo vệ bằng `i2cMutex`), tự calibrate gyro bias lúc đứng yên (non-blocking) và xuất dữ liệu thô đúng trục chip lên `/imu/data_raw` (`imu_link` xoay pitch 180° trong URDF vì chip lắp lật úp dưới nắp xe).
3. **Vẽ bản đồ (SLAM) & Tự hành (Navigation):**
   - **Lúc vẽ map (`start_mapping.sh`):** Người dùng lái xe bằng điện thoại/PC qua trang Web điều khiển của ESP32 (hoặc tay cầm RC); `slam_toolbox` ghép `/scan` + `/odom` dựng bản đồ 2D theo thời gian thực. Node `auto_map_saver.py` tự động lưu bản đồ mỗi 8 giây và lưu bản cuối ngay khi đóng cửa sổ RViz2.
   - **Lúc tự hành (`start_navigation.sh`):** `Nav2` tải bản đồ đã lưu, dùng `AMCL` định vị robot trên map, tính đường đi tránh vật cản và gửi lệnh vận tốc `/cmd_vel` xuống ESP32.

---

## 2. Danh sách linh kiện (BOM) & Thông số cơ khí

### Linh kiện điện tử
| STT | Linh kiện | Số lượng | Vai trò |
|---|---|---:|---|
| 1 | **ESP32 DOIT DevKit V1** (30 chân) | 1 | Vi điều khiển trung tâm (Wi-Fi + micro-ROS) |
| 2 | **Động cơ giảm tốc JGB37-520** (DC 12V, 110 RPM, hộp số 1:90, Encoder 11 PPR) | 2 | Truyền động 2 bánh vi sai & đo Odometry |
| 3 | **IC Driver cầu H DRV8870DDAR** (`R_isen = 0.25Ω`, `VREF = 3.3V`) | 2 | Điều khiển tốc độ & đảo chiều 2 motor |
| 4 | **LiDAR 2D YDLIDAR X2** | 1 | Quét vật cản 360° (tầm đo `0.12 – 8.0 m`) |
| 5 | **Cảm biến dòng/áp INA219** (I2C `0x40`) | 1 | Đo điện áp pin 3S, dòng điện (mA), công suất (W) |
| 6 | **IMU 6 trục MPU6500 / MPU6050** (GY-521, I2C `0x68`) *(tùy chọn)* | 1 | Đo tốc độ góc yaw ghép EKF (`robot_localization`) |
| 7 | **Màn hình TFT 2.8" ST7789** (240×320, SPI) | 1 | Dashboard hiển thị thông số & cảnh báo lỗi |
| 8 | **Pin 3S 18650 (11.1V–12.6V) + BMS HW-375** | 1 bộ | Nguồn chính cho toàn bộ xe |
| 9 | **Mạch hạ áp Buck 12V → 5V + LDO AMS1117-3.3V** | 1 bộ | Cấp `5V` (ESP32, LiDAR) và `3.3V` (TFT, I2C, pull-up) |
| 10 | **MOSFET N-channel SI2302 + Diode chống ngược** | 1 bộ | Đóng cắt nguồn motor LiDAR từ chân ESP32 |
| 11 | **Mạch thu RC STM32F103C8T6 + RF E01-2G4M27D/NRF24** *(tùy chọn)* | 1 | Tay cầm điều khiển từ xa chuẩn SBUS (`RX.pdf`) |

### Thông số cơ khí chuẩn (REP-103 — chi tiết trong [`ros2_urdf/robot_specs_notes.md`](ros2_urdf/robot_specs_notes.md))
- **Quy ước hệ trục:** `+X` tiến về phía màn hình LCD và bi xoay `CY-15A`; `+Y` sang trái (phía công tắc nguồn `KCD11` + jack DC); `+Z` hướng lên đỉnh LiDAR.
- **Kích thước thân xe:** `206 × 136 × 86 mm` (phủ bì 2 lốp rộng `208.6 mm`).
- **Đường kính bánh xe:** `65.0 mm` (`wheel_radius = 0.0325 m`).
- **Khoảng cách tâm 2 bánh:** `179.6 mm` (`wheel_separation = 0.1796 m`).
- **Độ phân giải Encoder Full-Quad (×4):** `11 PPR × 4 × 90 = 3960 ticks/vòng bánh`.
- **Tốc độ thực tế:** Tối đa `~0.34 m/s` không tải / `~0.28–0.32 m/s` có tải (tối ưu cho SLAM trong nhà).

---

## 3. Thiết kế Cơ khí 3D (CAD / STEP / STL) & Mạch PCB (Altium)

### 3.1. Cơ khí 3D (`hardware/mechanical/`)
Toàn bộ phần cơ khí được tách rõ thành 3 thư mục riêng phục vụ thiết kế, trao đổi 3D và gia công in 3D:
- **File thiết kế gốc SolidCraft (`.sc`):** [`hardware/mechanical/design_solidcraft/`](hardware/mechanical/design_solidcraft/) — gồm `thanxe_pro.sc`, `napxe_pro.sc`, `vo_rx_pro.sc`, `dem_cy15a.sc` và bản lắp ráp hoàn chỉnh `xeslam_pro_assembled.sc`.
- **File 3D chuẩn trung gian (`.STEP`):** [`hardware/mechanical/step/`](hardware/mechanical/step/) — chia riêng chi tiết vỏ in 3D ([`parts_3d_printed/`](hardware/mechanical/step/parts_3d_printed/)), linh kiện 3D lắp ráp ([`components/`](hardware/mechanical/step/components/)) và file lắp ráp tổng `xeslam_pro_assembled.STEP`.
- **File gia công in 3D (`.stl`):** [`hardware/mechanical/fabrication_stl/`](hardware/mechanical/fabrication_stl/) — sẵn sàng nạp vào Slicer (in không cần support ở các mặt đáy phẳng):
  - `thanxe_pro.stl` — Thân xe (đáy phẳng, bo góc trong `R_in = 8 mm` đồng bộ `R_out = 10 mm` đảm bảo góc dày `3.4 mm`, lỗ LCD `0.15 mm/bên`, lỗ `KCD11` `13.8 × 9.1 mm`, lỗ jack DC `Ø15 mm`, lỗ SMA `Ø13 mm`).
  - `napxe_pro.stl` — Nắp xe phẳng (gờ định vị `0.10 mm/bên`, 3 lỗ `YDLIDAR X2` `Ø3.3 mm`, 2 lỗ taro `Ø2.8 mm` gắn `MPU6050` lật úp bên dưới nắp).
  - `vo_rx_pro.stl` — Vỏ bảo vệ mạch thu RC `RX` (dung sai `0.15 mm/bên`, tháo rời/thay thế độc lập).
  - `dem_cy15a.stl` — Miếng độn bánh bi xoay `CY-15A` dày `4.08 mm` (cân bằng 3 bánh đồng phẳng tuyệt đối `0.00 mm`, bắt xuyên bằng 2 bulông `M3×14` hoặc `M3×16 mm`).

| Lắp ráp tổng thể 3D (Mặt trước & cổng kết nối) | Chế độ xuyên thấu nội thất (Mainboard, Pin, Motor, IMU) |
| :---: | :---: |
| ![CAD tổng thể góc 3/4](images/mechanical_cad/robot_cad_iso_front.png) | ![CAD xuyên thấu nội thất](images/mechanical_cad/robot_cad_iso_xray.png) |

| Mặt hông trực giao (3 bánh đồng phẳng với miếng độn `dem_cy15a`) | Chi tiết thân xe in 3D (`thanxe_pro`) |
| :---: | :---: |
| ![Mặt hông trực giao 3 bánh đồng phẳng](images/mechanical_cad/robot_cad_side_leveled.png) | ![Thân xe in 3D thanxe_pro](images/mechanical_cad/chassis_3d_printed_iso.png) |

### 3.2. Mạch điện tử PCB (`hardware/pcb/`)
- **Project Altium Designer gốc:** [`hardware/pcb/altium_project/`](hardware/pcb/altium_project/) — đầy đủ `.PrjPcb`, `.SchDoc`, `.PcbDoc`, `.OutJob` và thư viện tự tạo (`thuvienslam.SchLib`, `thuvienslam.PcbLib`).
- **Báo cáo & đầu ra kiểm tra:** [`hardware/pcb/outputs/`](hardware/pcb/outputs/) (Design Rule Check `.html`/`.drc`, Netlist `.NET`) cùng mô hình 3D mạch [`Machtx.step`](hardware/mechanical/step/components/Machtx.step) và sơ đồ nguyên lý [`Slam robot ros2.pdf`](Slam%20robot%20ros2.pdf).

| PCB 3D góc phối cảnh (ESP32, khay pin 3S, INA219, Headers) | PCB 3D mặt trên (Top View) |
| :---: | :---: |
| ![PCB 3D góc nghiêng](images/pcb/pcb_3d_iso.png) | ![PCB 3D mặt trên](images/pcb/pcb_3d_top.png) |

| PCB 3D mặt dưới (BMS 3S 20A, Buck 5V, LDO 3.3V, 2× DRV8870) | PCB 3D mặt cắt ngang (Side Profile) |
| :---: | :---: |
| ![PCB 3D mặt dưới](images/pcb/pcb_3d_bottom.png) | ![PCB 3D mặt bên](images/pcb/pcb_3d_front.png) |

---

## 4. Sơ đồ nguyên lý & Hướng dẫn đấu nối chi tiết

> File sơ đồ nguyên lý đầy đủ nằm trong repo:
> - Mạch chính Robot: [`Slam robot ros2.pdf`](Slam%20robot%20ros2.pdf)
> - Mạch thu sóng RC (STM32 + RF 2.4GHz xuất PWM/PPM/SBUS): [`RX.pdf`](RX.pdf)

### 4.1. Bảng đấu nối chân ESP32 DOIT DevKit V1

| Khối phần cứng | Tín hiệu / Chân linh kiện | Chân ESP32 | Ghi chú kỹ thuật |
|---|---|---:|---|
| **Motor Trái** (`DRV8870 U2`) | `IN1_LEFT` / `IN2_LEFT` | **`GPIO32`** / **`GPIO33`** | PWM 20 kHz, Slow Decay (`VM = 12V`, `VREF = 3.3V`) |
| **Encoder Trái** (`JGB37-520`) | `ENC_A_LEFT` / `ENC_B_LEFT` | **`GPIO36 (VP)`** / **`GPIO39 (VN)`** | Chân chỉ đọc (input-only), kéo trở pull-up ngoài `9.1kΩ` lên `3.3V` |
| **Motor Phải** (`DRV8870 U3`) | `IN1_RIGHT` / `IN2_RIGHT` | **`GPIO26`** / **`GPIO25`** | PWM 20 kHz, Slow Decay (`VM = 12V`, `VREF = 3.3V`) |
| **Encoder Phải** (`JGB37-520`) | `ENC_A_RIGHT` / `ENC_B_RIGHT` | **`GPIO34`** / **`GPIO35`** | Chân chỉ đọc (input-only), kéo trở pull-up ngoài `9.1kΩ` lên `3.3V` |
| **Bus I2C chung** (`INA219` + `MPU`) | `SDA` / `SCL` | **`GPIO27`** / **`GPIO14`** | `400 kHz`: `INA219` (`0x40`) + `MPU6500/6050` (`0x68` hoặc `0x69`), nguồn `3.3V` |
| **YDLIDAR X2** (`UART2`) | `LIDAR_TX` → ESP RX | **`GPIO4`** | UART2 RX, `115200 8N1`, bộ đệm RX 4096 byte |
| **YDLIDAR X2** (Điều khiển quay) | `LIDAR_PWM` / `LIDAR_EN` | **`GPIO17 (TX2)`** / **`GPIO13`** | `GPIO17` kích cực G MOSFET `Q1 (SI2302)` đóng mass motor 5V |
| **TFT 2.8" ST7789** (`VSPI`) | `MOSI` / `SCK` / `MISO` | **`GPIO23`** / **`GPIO18`** / **`GPIO19`** | SPI cứng tốc độ cao, nguồn `3.3V` |
| **TFT 2.8" ST7789** (Điều khiển) | `CS` / `RST` / `DC` | **`GPIO5`** / **`GPIO21`** / **`GPIO22`** | Gắn ngược 180° trên mặt trước xe (`setRotation(3)`) |
| **Mạch thu RC** (`RX.pdf`) | `SBUS2` (tín hiệu đã đảo qua `2SC1815`) | **`GPIO16 (RX2)`** | UART1 RX `100000 baud 8E2`, `rx_invert = true`, có `INPUT_PULLDOWN` |

### 4.2. Sơ đồ 6 dây màu động cơ JGB37-520
| Màu dây | Chức năng | Đấu nối |
|---|---|---|
| **Đỏ (Red)** | Nguồn motor `+` | `OUT1` / `OUT2` của `DRV8870` |
| **Trắng (White)** | Nguồn motor `-` | `OUT2` / `OUT1` của `DRV8870` |
| **Xanh dương (Blue)** | Nguồn Encoder `+` | `3.3V` |
| **Đen (Black)** | Nguồn Encoder `GND` | `GND` |
| **Vàng (Yellow)** | Xung Encoder kênh A | `ENC_A` (qua trở pull-up `9.1kΩ` lên `3.3V`) |
| **Xanh lá (Green)** | Xung Encoder kênh B | `ENC_B` (qua trở pull-up `9.1kΩ` lên `3.3V`) |

> **Lưu ý phần cứng quan trọng:**
> - Trên file [`Slam robot ros2.pdf`](Slam%20robot%20ros2.pdf) có ghi chú *"Lộn âm dương jack dc"* — khi làm mạch mới cần kiểm tra đúng cực `+DC` / `-DC` của Jack sạc 5.5mm.
> - `DRV8870` với `VREF = 3.3V` và `R_isen = 0.25Ω` giới hạn dòng đỉnh khoảng `~1.32A/kênh`, đủ cho tải định mức của `JGB37-520` (`≤ 1A`).
> - Không dùng `GPIO12` cho các ngoại vi kéo lên HIGH lúc khởi động vì đây là strapping pin điện áp Flash của ESP32.

---

## 5. Mô tả chi tiết các chức năng

### 5.1. Ba chế độ điều khiển & Cơ chế Reconnect thông minh
| Mode | Tên | Quyền điều khiển motor | Hành vi Wi-Fi / micro-ROS khi mất kết nối |
|---:|---|---|---|
| **1** | `PC SLAM AUTO` | Nhận `/cmd_vel` từ ROS 2 / Web Teleop, khóa tay cầm TX | Tự động reconnect Wi-Fi & micro-ROS Agent ở nền |
| **2** | `HYBRID PC+TX` | **Ưu tiên cần di chuyển từ TX** (gạt cần đè `/cmd_vel` ngay, thả cần `0.6s` trả về PC). Kênh ga chỉ giới hạn tốc độ lái TX, không làm chậm Nav2 | Vẫn lái bằng TX mượt mà **song song** với việc Core 0 tự reconnect ngầm |
| **3** | `TX MANUAL` | Lái hoàn toàn bằng tay cầm RC | Nếu đang kết nối vẫn đẩy dữ liệu lên PC vẽ map; nếu mất kết nối thì chuyển `STANDBY`, **không tự reconnect** để lái RC thuần |

### 5.2. An toàn (Failsafe) & Cảnh báo thông minh trên LCD / Web
- **Failsafe 1.0 giây:** Mất lệnh `/cmd_vel` hoặc mất khung SBUS quá `1.0 s` → tự động phanh dừng 2 bánh.
- **Phát hiện lỗi Encoder (2 chế độ):** Tự phát hiện cả **ngược dây encoder** (quay ngược lệnh > `0.8s`) lẫn **không có / đứt dây encoder** (cấp PWM ≥ 75 có nguồn 12V nhưng 0 xung > `1.0s`) → tự phanh cả 2 bánh và giữ trạng thái lỗi cho tới khi có xung hợp lệ trở lại.
- **Cảnh báo ĐỎ + dấu `!` đồng bộ theo chức năng:** Trên cả màn hình TFT 2.8" lẫn trang Web, bất kỳ mô-đun nào không tìm thấy hoặc lỗi (`IMU`, `Encoder`, `YDLIDAR`, `INA219/12V`, `SBUS RX`, `Wi-Fi`, `PC Agent`) sẽ tự động chuyển **cả nhãn trạng thái lẫn toàn bộ thông số phụ thuộc** sang **màu ĐỎ kèm dấu `!`** (ví dụ: không lắp IMU → `!IMU GZ:--.-- AZ:--.- [!]`; đứt encoder → `!V`, `!W`, `!RPM`, `!X/Y/YAW` đều chuyển ĐỎ có `!`; rút LiDAR → ô Radar hiện `!NO LIDAR!`).
- **Cảnh báo pin yếu (3S):** Khi `≤ 15%` hoặc `< 10.2V`, cảnh báo nhấp nháy trên LCD & publish trạng thái lên `/battery_state` (không tự cắt ngang lúc đang chạy SLAM).

### 5.3. Trang Web Điều khiển, Cấu hình, Captive Portal & Web OTA
- **Captive Portal tự động (`SLAM_ROBOT_SETUP`):** Nếu không nối được Wi-Fi đã lưu sau `15 giây`, ESP32 tự phát Wi-Fi `SLAM_ROBOT_SETUP` kèm DNS Captive Portal — chọn Wi-Fi này trên điện thoại/PC sẽ **tự bung trang cấu hình** mà không cần gõ `192.168.4.1`.
- **Web Dashboard (`http://<IP-ESP32>` hoặc `http://slamrobot.local`):**
  - Bàn phím / nút cảm ứng lái xe trực tiếp (`▲ ▼ ◀ ▶ ■` hoặc `W A S D` / mũi tên, thanh trượt tốc độ thẳng & xoay).
  - Xem trực tiếp toàn bộ cảm biến (2 Hz) + **Radar LiDAR 2D** + nút **Quét I2C (27/14)** + nút **Calib Gyro IMU**.
  - Chỉnh & lưu trực tiếp vào Flash (NVS): Wi-Fi, IP/Port Agent, `Kp/Ki/Kd`, `ticks_per_rev`, `wheel_radius`, `wheel_separation`, dấu đảo motor/encoder, map kênh SBUS.
  - **Web OTA (`.bin`):** Nạp firmware không dây qua trình duyệt (tự phanh motor, tắt LiDAR, tạm dừng micro-ROS trước khi ghi Flash).

### 5.4. Giao tiếp ROS 2 (micro-ROS Topics)
- **ESP32 Publish:** `/scan` (`LaserScan`), `/odom` (`Odometry`, `odom → base_footprint`), `/imu/data_raw` (`Imu`, `imu_link`), `/battery_state` (`BatteryState`), `/robot_status` (`String`).
- **ESP32 Subscribe:** `/cmd_vel` (`Twist`), `/lidar_enable` (`Bool`), `/reset_odom` (`Bool`), `/set_mode` (`UInt8`), `/ota_enable` (`Bool`).

---

## 6. Cấu trúc thư mục & Code test từng chức năng

```text
.
├── README.md                  # Tài liệu tổng quan & hướng dẫn toàn tập (file này)
├── HUONG_DAN_CHAY.md          # Sổ tay vận hành nhanh SLAM & Navigation
├── SPEC.md                    # Bản đặc tả kỹ thuật chốt chức năng hệ thống
├── Slam robot ros2.pdf        # Sơ đồ nguyên lý mạch chính ESP32
├── RX.pdf                     # Sơ đồ nguyên lý & PCB mạch thu RC STM32 + SBUS
├── hardware/                  # Toàn bộ file thiết kế phần cứng (Cơ khí 3D + Mạch PCB)
│   ├── mechanical/
│   │   ├── design_solidcraft/ # File thiết kế gốc SolidCraft (.sc)
│   │   ├── step/              # File 3D chuẩn STEP (parts_3d_printed/, components/, full assembly)
│   │   └── fabrication_stl/   # File gia công in 3D (.stl) sẵn sàng in
│   └── pcb/
│       ├── altium_project/    # Project Altium Designer gốc (.PrjPcb, .SchDoc, .PcbDoc, .SchLib, .PcbLib)
│       └── outputs/           # Báo cáo DRC, Netlist
├── images/                    # Hình ảnh trực quan dự án
│   ├── real_robot/            # Ảnh chụp thực tế robot & giao diện Web Dashboard
│   ├── mechanical_cad/        # Ảnh render 3D cơ khí trong phần mềm CAD
│   └── pcb/                   # Ảnh render 3D mạch PCB (mặt trên, mặt dưới, phối cảnh)
├── slam_robot_firmware/       # Firmware CHÍNH cho ESP32 (PlatformIO + micro-ROS + Web + OTA)
├── xeslam_ros2/               # Bộ chạy ROS 2 trên Ubuntu (SLAM tự lưu map + Nav2)
├── ros2_urdf/                 # Mô hình cơ khí xeslam.urdf, ekf.yaml, robot_specs_notes.md
└── Code test/                 # Các bài code test RIÊNG LẺ từng phần cứng (tham khảo & kiểm tra mạch)
    ├── INA219_test/           # Test đọc áp/dòng/công suất INA219 (I2C 27/14)
    ├── runlidar/              # Test đọc YDLIDAR X2 & đẩy /scan lên micro-ROS
    ├── Tesetencoder/          # Test đọc Encoder Full-Quad, PID 2 bánh & đẩy /odom
    ├── docencodercopdi/       # Bản Arduino (.ino) test PID + Encoder qua Serial Plotter
    ├── test_imu/              # Test đọc MPU6500/6050 & đẩy /imu lên micro-ROS
    ├── testmpu6050/           # Bản Arduino (.ino) test lọc nhiễu & đọc raw MPU qua Serial
    ├── TFTSlamgiaodien/       # Bản Arduino (.ino) test vẽ giao diện Dashboard màn TFT 2.8"
    └── Testmicroros/          # Test kết nối Wi-Fi micro-ROS Agent bằng dữ liệu /scan giả lập
```

> **Gợi ý cho người mới dựng mạch lần đầu:** Hãy nạp thử các bài trong [`Code test/`](Code%20test/) từng khối một (`INA219_test` → `TFTSlamgiaodien` → `docencodercopdi` → `runlidar` → `testmpu6050`) để đảm bảo phần cứng hoạt động chuẩn trước khi nạp firmware chính `slam_robot_firmware/`.

---

## 7. Hướng dẫn cài đặt & Chạy từng bước (từ A → Z)

### Bước 1 — Tải dự án, cài môi trường & Nạp Firmware chính lên ESP32
1. Clone dự án về máy:
   ```bash
   git clone https://github.com/Locdoanthe/esp32-slam-robot-ros2.git
   cd esp32-slam-robot-ros2
   ```
2. Cài **VS Code** + extension **PlatformIO IDE** (hoặc `pio` CLI).
3. Mở thư mục `slam_robot_firmware/`, kiểm tra bảng phân vùng OTA đã khai báo sẵn trong `platformio.ini` (`partitions_ota.csv`, 2 slot × 1.875 MB).
4. Cắm cáp USB vào ESP32 và nạp firmware lần đầu:
   ```bash
   cd slam_robot_firmware
   pio run -t upload
   ```
5. **Cấu hình Wi-Fi & IP PC (không cần sửa code):**
   - Bật nguồn pin 12V cho robot. Sau ~15 giây chưa thấy Wi-Fi cũ, ESP32 tự phát Wi-Fi **`SLAM_ROBOT_SETUP`**.
   - Dùng điện thoại hoặc laptop kết nối vào **`SLAM_ROBOT_SETUP`** → trang cấu hình tự động hiện ra.
   - Chọn mạng Wi-Fi 2.4 GHz của bạn, nhập mật khẩu, điền **Ubuntu Agent IP** (kiểm tra trên Ubuntu bằng `hostname -I`, port `8888`) → bấm **Lưu Wi-Fi & Kết nối lại**.
   - Từ các lần sau, mở **`http://<IP-trên-màn-TFT>`** hoặc **`http://slamrobot.local`** để xem cảm biến, lái xe, hiệu chuẩn và nạp **Web OTA** không dây!

### Bước 2 — Hiệu chuẩn chiều quay bánh xe (làm 1 lần duy nhất)
1. Kê gầm xe lên cho 2 bánh quay tự do, bật pin 12V và mở trang Web của xe.
2. Bấm giữ nút **`▲` (Tiến)** ở tốc độ thấp (`~0.10 m/s`):
   - Cả 2 bánh phải quay đẩy xe **TIẾN về phía màn hình LCD** và không báo lỗi `!ENC`.
   - Nếu bánh nào quay ngược hoặc báo `!ENC ERR`, vào khung **Cơ khí & PID** trên trang Web đổi `1` ↔ `-1` ở ô **Đảo Motor** / **Đảo Encoder** của bánh đó rồi bấm **Lưu vào Flash** (áp dụng ngay lập tức).

### Bước 3 — Cài đặt ROS 2 Humble & các gói cần thiết trên Ubuntu 22.04
```bash
sudo apt update
sudo apt install -y \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-robot-state-publisher \
  ros-humble-rviz2 \
  ros-humble-teleop-twist-keyboard \
  ros-humble-robot-localization
```
Cài thêm **micro-ROS Agent** (`micro_ros_agent` — hỗ trợ `udp4 --port 8888`) từ package chính chủ hoặc build workspace `~/microros_ws` theo hướng dẫn của [micro-ROS](https://github.com/micro-ROS/micro_ros_setup). Nếu bật tường lửa `ufw`, mở cổng UDP 8888:
```bash
sudo ufw allow 8888/udp
```

### Bước 4 — Chạy vẽ bản đồ (SLAM) & Tự động lưu Map
1. Đặt robot nằm phẳng trên sàn, bật công tắc pin 12V, đảm bảo màn hình TFT hiện `IP` và `LIDAR: OK`.
2. Trên Ubuntu, chạy đúng 1 lệnh:
   ```bash
   cd xeslam_ros2
   ./start_mapping.sh
   ```
3. Chờ `2–3 giây` cho TFT báo `AGENT: OK` và RViz2 hiện mô hình xe 3D + tia laser đỏ + bản đồ.
   - *(Kiểm tra hướng tia LiDAR 1 lần đầu: giơ tay trước mặt LCD, cụm điểm đỏ trên RViz2 phải hiện phía trước đầu xe. Nếu bị ngược ra sau, sửa `rpy="0.0 0.0 3.14159265"` ở `laser_joint` trong `ros2_urdf/xeslam.urdf`.)*
4. Mở trang Web của xe trên điện thoại (tốc độ `~0.15 – 0.22 m/s`), lái chậm 1 vòng quanh phòng cho bản đồ vẽ kín tường.
5. **Lưu bản đồ:** Chỉ cần **bấm dấu `[X]` đóng cửa sổ RViz2** (hoặc `Ctrl+C`). Hệ thống tự động lưu bản đồ mới nhất vào `xeslam_ros2/maps/my_map.yaml` (+ `my_map.pgm`) và tắt sạch mọi tiến trình!

### Bước 5 — Chạy tự hành tránh vật cản (Navigation / Nav2)
1. Chạy đúng 1 lệnh trên Ubuntu:
   ```bash
   cd xeslam_ros2
   ./start_navigation.sh
   ```
   *(Hoặc chỉ định bản đồ khác: `./start_navigation.sh ten_map`, hoặc bật lọc EKF khi đã gắn IMU: `./start_navigation.sh use_ekf:=true`.)*
2. Trên RViz2:
   - Nếu đặt xe đúng điểm xuất phát lúc vẽ map `(0, 0)`, AMCL tự khởi tạo vị trí ngay. Nếu đặt chỗ khác, bấm **`2D Pose Estimate`** kéo mũi tên theo vị trí & hướng mũi xe sao cho tia laser đỏ khớp tường.
   - Bấm **`Nav2 Goal`** kéo mũi tên tới điểm đích bất kỳ → robot tự tìm đường, né vật cản và di chuyển tới đích!
3. Bấm dấu **`[X]` đóng cửa sổ RViz2** để tắt sạch Navigation.

*(Chi tiết xử lý lỗi & mở rộng xem thêm tại [`HUONG_DAN_CHAY.md`](HUONG_DAN_CHAY.md).)*

---

## 8. Tài liệu tham khảo

Dự án tham khảo và sử dụng mã nguồn / tài liệu từ các kho lưu trữ chính sau:
1. **Driver & cấu hình YDLIDAR trên ROS 2:** [https://github.com/manhbt/ydlidar_ros2_driver](https://github.com/manhbt/ydlidar_ros2_driver)
2. **micro-ROS Arduino cho ESP32 (Kaia.ai):** [https://github.com/kaiaai/micro_ros_arduino_kaiaai](https://github.com/kaiaai/micro_ros_arduino_kaiaai)
3. **Thư viện giải mã LiDAR cho ESP32 (Kaia.ai LDS):** [https://github.com/kaiaai/LDS](https://github.com/kaiaai/LDS)
4. **micro-ROS Arduino (Humble):** [https://github.com/micro-ROS/micro_ros_arduino](https://github.com/micro-ROS/micro_ros_arduino)
5. **Thư viện Encoder phần cứng PCNT cho ESP32:** [https://github.com/madhephaestus/ESP32Encoder](https://github.com/madhephaestus/ESP32Encoder)
6. **ROS 2 SLAM Toolbox & Navigation2 (Nav2):** [https://github.com/SteveMacenski/slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) · [https://github.com/ros-planning/navigation2](https://github.com/ros-planning/navigation2)
