# Ghi chú thông số cơ khí & phần cứng 2WD SLAM Robot (`xeslam_robot`)
> Tài liệu đi kèm file `xeslam.urdf` để mang sang Ubuntu làm ROS 2 + SLAM (`slam_toolbox` + `robot_localization`) — chứa toàn bộ thông số **không nằm trong thẻ URDF**.

---

## 1. Quy ước hệ trục & tọa độ gốc (ROS 2 REP-103)
- **`+X`**: Tiến thẳng (hướng về mặt màn hình **LCD** và bánh bi xoay **CY-15A**).
- **`+Y`**: Sang **bên trái** của xe.
- **`+Z`**: Hướng **lên trên**.
- **`base_footprint`**: Điểm chiếu trên mặt đất (`z = 0.000 m`).
- **`base_link`**: Tâm trục nối 2 bánh chủ động (`z = +0.0325 m` so với `base_footprint`).

### Bảng tọa độ các link trong `xeslam.urdf` (đo từ CAD `xeslam_pro_assembled.sc`)
| Joint / Link | Parent | `xyz` (m) | `rpy` (rad) | Ghi chú |
|---|---|---|---|---|
| `base_link` | `base_footprint` | `0.0, 0.0, 0.0325` | `0, 0, 0` | Bằng đúng bán kính bánh xe |
| `left_wheel_link` | `base_link` | `0.0, +0.0898, 0.0` | `0, 0, 0` | `axis = 0 1 0` (quay dương = tiến). **Bánh cùng phía công tắc KCD11 + jack DC** |
| `right_wheel_link` | `base_link` | `0.0, -0.0898, 0.0` | `0, 0, 0` | `axis = 0 1 0` (quay dương = tiến). Bánh cùng phía lỗ anten SMA |
| `caster_wheel_link` | `base_link` | `+0.1331, 0.0, -0.02456` | `0, 0, 0` | Bi `CY-15A` `Ø15.88 mm` + miếng độn in 3D `dem_cy15a.stl` dày `4.08 mm` (cả 3 bánh đồng phẳng ở `Z_cad = -68.08 mm`) |
| `imu_link` (`MPU6050`) | `base_link` | `+0.0681, 0.0, +0.07343` | `0, 3.14159265, 0` | Lật úp dưới nắp, cách mặt đất `105.93 mm` |
| `laser_frame` (`YDLIDAR X2`) | `base_link` | `+0.0681, 0.0, +0.1190` | `0, 0, 0`* | Tâm đầu quay, cách mặt đất `~151.5 mm` |

> [!WARNING]
> Trong file CAD, giá bánh bên phía công tắc tên là `khungbanhxe_phai`, nhưng theo REP-103 (nhìn từ sau xe về phía LCD) nó là bánh **TRÁI**. Đi dây motor/encoder theo bảng trên, đừng theo tên trong CAD.

> \* Nhớ kiểm tra góc `yaw` thực tế của `MPU6050` và `YDLIDAR X2` theo mục 3 & 4 bên dưới.

---

## 2. Động cơ JGB37-520 (12V, 110 RPM) & Encoder → Topic `/odom`
### Thông số tra từ datasheet động cơ
- **Model:** `JGB37-520`, điện áp `DC 12V`, chiều dài hộp số `L = 24 mm`
- **Tỷ số truyền hộp số (`gear_ratio`):** **`90`** (`1:90`)
- **Số xung gốc trục rotor (`encoder_ppr`):** **`11` xung/vòng** *(không phải tỷ số truyền!)*
- **Tốc độ không tải:** `110 RPM` (~`0.37 m/s`) · **Có tải định mức:** `85 RPM` (~`0.29 m/s`)
- **Mô-men định mức:** `10.0 kg·cm` (Max `15.0 kg·cm`) · **Dòng chạy:** `≤ 1 A` (kẹt trục `2.3 A`)

### Số xung / 1 vòng bánh xe (`ticks_per_rev`)
- Đọc **×1** (1 kênh, 1 cạnh): `11 × 90 =` **`990`** xung/vòng
- Đọc **×2** (2 cạnh): `11 × 2 × 90 =` **`1980`** xung/vòng
- Đọc **×4** (chuẩn **STM32 Timer Encoder Mode `TI12`**, đọc đủ 4 cạnh A/B): `11 × 4 × 90 =` **`3960`** xung/vòng

### Thông số động học xe vi sai (Differential Drive)
- **Bán kính bánh xe (`wheel_radius`):** `R = 0.0325 m` (đường kính lốp `65.0 mm`, chu vi `C = 0.2042035 m`)
- **Khoảng cách tâm 2 bánh (`wheel_separation`):** `L = 0.1796 m` (`179.6 mm`)
- **Công thức tính Odometry trong firmware / ROS2 node:**
  - Quãng đường bánh trái / phải trong chu kỳ `dt`:
    - `d_left  = (delta_ticks_left  / ticks_per_rev) * 2 * pi * R`
    - `d_right = (delta_ticks_right / ticks_per_rev) * 2 * pi * R`
  - Quãng đường & góc quay xe:
    - `d_center = (d_right + d_left) / 2.0`
    - `d_theta  = (d_right - d_left) / L`
  - Vận tốc (`twist`):
    - `vx   = d_center / dt`  (`m/s`)
    - `vyaw = d_theta  / dt`  (`rad/s`)
  - Cập nhật vị trí `(x, y, theta)`:
    - `x     += d_center * cos(theta + d_theta / 2.0)`
    - `y     += d_center * sin(theta + d_theta / 2.0)`
    - `theta += d_theta`

### Sơ đồ 6 dây màu JGB37-520
| Màu dây | Chức năng |
|---|---|
| **Đỏ (Red)** | Nguồn motor `+` (đảo với Trắng để đổi chiều quay) |
| **Trắng (White)** | Nguồn motor `-` |
| **Xanh dương (Blue)** | Nguồn encoder `+` (`3.3V – 5V`) |
| **Đen (Black)** | Nguồn encoder `GND` |
| **Vàng (Yellow)** | Kênh xung Encoder **A** |
| **Xanh lá (Green)** | Kênh xung Encoder **B** |

### Checklist hiệu chuẩn (Calibration) khi chạy thực tế
1. **Đảo dấu 1 bên motor** trong code sao cho khi xe chạy tiến (`+X`), cả `delta_ticks_left` và `delta_ticks_right` đều **tăng dương**.
2. **Kiểm tra `ticks_per_rev`:** Đánh dấu bút lên lốp, xoay tay đúng **5 vòng**, lấy tổng xung chia 5 (phòng hộp số thực tế là `89.x` thay vì `90.0`).
3. **Chỉnh `wheel_radius`:** Cho xe chạy thẳng đúng `1.00 m` trên sàn. Nếu `/odom` báo `x_odom`, sửa: `R_new = R_old * (1.00 / x_odom)`.
4. **Chỉnh `wheel_separation`:** Cho xe xoay tại chỗ đúng `360°` (`6.2832 rad`). Nếu `/odom` báo `yaw_odom`, sửa: `L_new = L_old * (yaw_odom / 6.2832)`.

### Yêu cầu topic `/odom` (`nav_msgs/Odometry`)
- `header.frame_id = "odom"`
- `child_frame_id  = "base_footprint"`
- Tần số publish: **`20 – 50 Hz`**
- Điền ma trận `pose.covariance` và `twist.covariance` khác 0 (ví dụ đường chéo `0.01` cho `x, y, vx` và `0.03` cho `yaw, vyaw`).
- **Lưu ý:** Nếu dùng `robot_localization` (`ekf.yaml` kèm theo), **TẮT** publish TF `odom → base_footprint` trong node odometry bánh xe để tránh xung đột 2 nguồn phát cùng 1 TF (để `ekf_node` phát TF đó!).

---

## 3. IMU `MPU6050` → Topic `/imu/data_raw` (`sensor_msgs/Imu`)
- **Địa chỉ I2C:** `0x68` (chân `AD0 = GND`) hoặc `0x69` (`AD0 = VCC`).
- **Quy đổi sang đơn vị SI bắt buộc của ROS 2:**
  - Nếu cấu hình Accel `±2g`: `a (m/s²) = raw / 16384.0 * 9.80665`
  - Nếu cấu hình Gyro `±250°/s`: `w (rad/s) = raw / 131.0 * (pi / 180.0)`
- **Hiệu chuẩn Gyro Bias:** Khi vừa cấp nguồn, để xe đứng yên **1–2 giây**, lấy trung bình 200–500 mẫu `(gx, gy, gz)` làm `bias` và trừ đi ở mọi lần đọc sau.
- **Hướng lắp chuẩn (lật úp dưới nắp `napxe_pro`):**
  - Mạch `GY-521` áp lưng PCB lên mặt dưới nắp (`Z = 40.0`), mặt chip quay **xuống dưới (`-Z_xe`)**, hàng 8 chân cắm (`-X_imu`) hướng về **`+X_xe`** (phía màn LCD), 2 lỗ ốc giữ nguyên tại `(94.8, -72.62)` và `(94.8, -57.38)` (cách khay pin `Machtx` bên dưới `3.89 mm`).
  - Suy ra: **`+X_imu = -X_xe`**, **`+Y_imu = +Y_xe`**, **`+Z_imu = -Z_xe`**.
  - Vì vậy URDF đã đặt chuẩn **`imu_joint rpy = "0.0 3.14159265 0.0"`** (xoay **pitch `180°`**).
- **Firmware gửi dữ liệu THÔ theo trục của chip, KHÔNG tự xoay trục** — để `robot_localization` / TF2 tự xoay qua `imu_link`.
- **Test xác nhận nhanh khi chip lật úp (làm 1 lần):**
  1. Xe đứng yên trên mặt phẳng → `linear_acceleration.z ≈ -9.81 m/s²` (**âm** vì chip quay xuống!).
  2. Nâng **đầu xe (phía LCD, `+X_xe`)** lên ~30° → giá trị thô **`accel_x ≈ -4.9 m/s²`** (vì `-X_imu` hướng về đầu xe).
  3. Quay xe **ngược chiều kim đồng hồ** (nhìn từ trên xuống) → giá trị thô **`angular_velocity.z < 0`** (âm vì `+Z_imu` hướng xuống; TF2/EKF tự lật lại thành dương cho xe).
- **Header & Tần số:** `header.frame_id = "imu_link"`, tần số **`50 – 100 Hz`**, điền `angular_velocity_covariance[8] = 0.001`.

---

## 4. LiDAR `YDLIDAR X2` → Topic `/scan` (`sensor_msgs/LaserScan`)
- **Driver ROS 2:** Dùng `ydlidar_ros2_driver` (cần build `YDLidar-SDK` trước). Tham số cho X2:
```yaml
ydlidar_ros2_driver_node:
  ros__parameters:
    port: /dev/ttyUSB0
    frame_id: laser_frame
    baudrate: 115200
    lidar_type: 1          # TYPE_TRIANGLE
    device_type: 0         # serial
    sample_rate: 3
    isSingleChannel: true  # BẮT BUỘC với X2 (X2 không có kênh lệnh) - thiếu là không kết nối được
    support_motor_dtr: true
    intensity: false
    reversion: false       # true = lật 180° (cách khác để sửa yaw ngược)
    inverted: true
    fixed_resolution: true
    auto_reconnect: true
    angle_min: -180.0
    angle_max: 180.0
    range_min: 0.1
    range_max: 8.0
    frequency: 7.0         # X2 không chỉnh được tốc độ qua phần mềm, thực tế ~7 Hz
```
- **Quyền cổng USB:** `sudo usermod -aG dialout $USER` rồi đăng xuất/đăng nhập lại.
- **Header:** Bắt buộc đặt `frame_id: "laser_frame"` khớp đúng tên link trong `xeslam.urdf`.
- **Kiểm tra góc `yaw` trong RViz2:**
  1. Bật `robot_state_publisher` + `ydlidar_ros2_driver` + RViz2 (`Fixed Frame = base_link`).
  2. Giơ tay chắn trước **mặt LCD (đầu xe `+X`)**.
  3. Nếu cụm điểm laser hiện đúng ở đầu trục **đỏ (`+X`)** → `rpy = "0 0 0"` là chuẩn.
  4. Nếu hiện ngược ở phía sau (`-X`) → sửa `<joint name="laser_joint">` thành `rpy="0.0 0.0 3.1415926"`.

---

## 5. Lệnh chạy nhanh kiểm tra `xeslam.urdf` trên Ubuntu (ROS 2 Humble / Jazzy)
```bash
# 1. Cài gói hiển thị URDF (nếu chưa có)
sudo apt install ros-$ROS_DISTRO-robot-state-publisher ros-$ROS_DISTRO-joint-state-publisher-gui ros-$ROS_DISTRO-rviz2 ros-$ROS_DISTRO-robot-localization liburdfdom-tools

# 2. Kiểm tra file URDF không lỗi cú pháp
check_urdf xeslam.urdf

# 3. Phát TF từ URDF (terminal 1)
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat xeslam.urdf)"

# 4. Giả lập góc bánh xe (terminal 2)
ros2 run joint_state_publisher_gui joint_state_publisher_gui

# 5. Mở RViz2 (terminal 3) -> đổi Fixed Frame = base_footprint -> Add RobotModel & TF
rviz2
```
