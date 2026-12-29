#pragma once

#include <Arduino.h>

// ================= MOTOR & ENCODER (JGB37-520 + DRV8870) =================
// Schematic: Slam robot ros2.pdf
#define PIN_ENC_L_A     36  // VP (input only, pull-up 9.1k)
#define PIN_ENC_L_B     39  // VN (input only, pull-up 9.1k)
#define PIN_MOT_L_IN1   32
#define PIN_MOT_L_IN2   33

#define PIN_ENC_R_A     34  // input only, pull-up 9.1k
#define PIN_ENC_R_B     35  // input only, pull-up 9.1k
#define PIN_MOT_R_IN1   26
#define PIN_MOT_R_IN2   25

// ================= SHARED I2C (INA219 0x40 + MPU6500 0x68) =================
#define PIN_I2C_SDA     27
#define PIN_I2C_SCL     14
#define I2C_CLOCK_HZ    400000

// ================= YDLIDAR X2 (UART2) =================
#define PIN_LIDAR_RX    4   // YDLIDAR TX -> ESP32 GPIO4
#define PIN_LIDAR_PWM   17  // TX2 -> MOSFET Q1 (SI2302) L_MOT
#define PIN_LIDAR_EN    13  // D13 -> LIDAR_EN

// ================= RC RECEIVER SBUS (UART1) =================
// RX.pdf SBUS2 (da dao qua 2SC1815) -> GPIO16 (RX2 dang trong tren ESP32)
#define PIN_SBUS_RX     16
#define SBUS_BAUDRATE   100000
#define SBUS_INVERT_RX  true

// ================= TFT 2.8" ST7789 (SPI) =================
#define PIN_TFT_CS      5
#define PIN_TFT_RST     21
#define PIN_TFT_DC      22
// Hardware VSPI: MOSI=23, SCK=18, MISO=19

// ================= SYSTEM CONSTANTS =================
#define MOTOR_PWM_FREQ  20000
#define MOTOR_PWM_RES   8
#define CONTROL_PERIOD_MS   20    // 50 Hz PID + Odometry
#define IMU_SAMPLE_PERIOD_US 5000 // 200 Hz IMU raw sampling
#define IMU_PUBLISH_MS      20    // 50 Hz /imu/data_raw
#define ODOM_PUBLISH_MS     40    // 25 Hz /odom
#define BATTERY_PUBLISH_MS  1000  // 1 Hz /battery_state
#define STATUS_PUBLISH_MS   1000  // 1 Hz /robot_status
#define POWER_SAMPLE_MS     500   // 2 Hz INA219 read
#define FAILSAFE_TIMEOUT_MS 1000  // 1.0 s dung xe khi mat lenh
#define HYBRID_RELEASE_MS   600   // 0.6 s sau khi tha can TX -> tra quyen cho PC

#define LOW_BAT_PCT_THRESH  15
#define LOW_BAT_VOLT_THRESH 10.2f

#define AP_SETUP_SSID       "SLAM_ROBOT_SETUP"
#define MDNS_HOSTNAME       "slamrobot"
#define WIFI_CONNECT_TIMEOUT_MS 15000
