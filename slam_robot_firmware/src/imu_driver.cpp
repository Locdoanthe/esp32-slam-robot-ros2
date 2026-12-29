#include "imu_driver.h"
#include "pins.h"
#include <Wire.h>
#include <math.h>

static constexpr float GRAVITY       = 9.80665f;
static constexpr float ACC_SCALE     = GRAVITY / 16384.0f;              // +-2g -> m/s^2
static constexpr float GYRO_SCALE    = (M_PI / 180.0f) / 131.0f;        // +-250 deg/s -> rad/s
static constexpr float ACC_ALPHA     = 0.20f;                           // fc ~ 8 Hz @ 200 Hz
static constexpr float GYRO_ALPHA    = 0.30f;                           // fc ~ 14 Hz @ 200 Hz
static constexpr float GYRO_DEADBAND = 0.005f;                          // rad/s

bool ImuDriver::writeReg(uint8_t reg, uint8_t val) {
  if (xSemaphoreTake(g_robot.i2cMutex, pdMS_TO_TICKS(10)) != pdTRUE) return false;
  Wire.beginTransmission(_addr);
  Wire.write(reg);
  Wire.write(val);
  bool ok = (Wire.endTransmission() == 0);
  xSemaphoreGive(g_robot.i2cMutex);
  return ok;
}

bool ImuDriver::readBytes(uint8_t reg, uint8_t* buf, size_t len) {
  if (xSemaphoreTake(g_robot.i2cMutex, pdMS_TO_TICKS(10)) != pdTRUE) return false;
  Wire.beginTransmission(_addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    xSemaphoreGive(g_robot.i2cMutex);
    return false;
  }
  size_t got = Wire.requestFrom((int)_addr, (int)len, (int)true);
  bool ok = (got == len);
  if (ok) {
    for (size_t i = 0; i < len; i++) buf[i] = (uint8_t)Wire.read();
  }
  xSemaphoreGive(g_robot.i2cMutex);
  return ok;
}

bool ImuDriver::readRaw(int16_t& ax, int16_t& ay, int16_t& az, int16_t& gx, int16_t& gy, int16_t& gz) {
  uint8_t raw[14];
  if (!readBytes(0x3B, raw, 14)) return false;
  ax = (int16_t)((raw[0] << 8) | raw[1]);
  ay = (int16_t)((raw[2] << 8) | raw[3]);
  az = (int16_t)((raw[4] << 8) | raw[5]);
  gx = (int16_t)((raw[8] << 8) | raw[9]);
  gy = (int16_t)((raw[10] << 8) | raw[11]);
  gz = (int16_t)((raw[12] << 8) | raw[13]);
  return true;
}

bool ImuDriver::begin(bool quiet) {
  _ready = false;
  _filterInit = false;

  // Thu dia chi 0x68 (mac dinh code test), fallback 0x69
  uint8_t addrs[2] = {0x68, 0x69};
  bool found = false;
  for (uint8_t a : addrs) {
    _addr = a;
    uint8_t id = 0;
    if (readBytes(0x75, &id, 1) && (id == 0x70 || id == 0x68 || id == 0x71 || id == 0x73)) {
      _whoAmI = id;
      found = true;
      break;
    }
  }

  if (!found) {
    if (!quiet && !_missingLogged) {
      Serial.println("[IMU] Khong tim thay MPU6500/MPU6050 tren I2C (27/14)");
      _missingLogged = true;
    }
    portENTER_CRITICAL(&g_robot.stateMux);
    g_robot.imu.health = IMU_ERR;
    g_robot.imu.hz = 0.0f;
    portEXIT_CRITICAL(&g_robot.stateMux);
    return false;
  }

  _missingLogged = false;
  Serial.printf("[IMU] Tim thay 0x%02X (WHO_AM_I=0x%02X)\n", _addr, _whoAmI);

  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.imu.i2cAddr = _addr;
  g_robot.imu.whoAmI = _whoAmI;
  portEXIT_CRITICAL(&g_robot.stateMux);

  // Wake up & cau hinh thang do chuan ROS 2 (khong dung delay() de an toan trong controlTask)
  writeReg(0x6B, 0x00); // PWR_MGMT_1: thuc day, clock noi
  writeReg(0x19, 0x00); // SMPLRT_DIV = 0
  writeReg(0x1A, 0x03); // CONFIG: DLPF_CFG=3 (Gyro ~41 Hz)
  writeReg(0x1B, 0x00); // GYRO_CONFIG: +-250 deg/s
  writeReg(0x1C, 0x00); // ACCEL_CONFIG: +-2g
  if (_whoAmI == 0x70 || _whoAmI == 0x71) {
    writeReg(0x1D, 0x03); // ACCEL_CONFIG2 (MPU6500/9250): DLPF ~44.8 Hz
  }

  _ready = true;
  _errCount = 0;
  _sampleCount = 0;
  _lastHzMs = millis();
  return true;
}

void ImuDriver::calibrateGyroBlocking(uint16_t samples) {
  if (!_ready) return;

  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.imu.health = IMU_CALIBRATING;
  portEXIT_CRITICAL(&g_robot.stateMux);

  Serial.println("[IMU] Dang calibrate Gyro Bias luc khoi dong (~1.2s)...");
  delay(20);

  // Chi calibrate GYRO BIAS, KHONG cham offset Accel vi chip lat up (Z ~ -9.81 m/s^2)
  double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
  uint16_t valid = 0;
  for (uint16_t i = 0; i < samples; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readRaw(ax, ay, az, gx, gy, gz)) {
      sumX += (double)gx;
      sumY += (double)gy;
      sumZ += (double)gz;
      valid++;
    }
    delay(4);
  }

  if (valid > 50) {
    _gyroBiasX = (float)(sumX / valid);
    _gyroBiasY = (float)(sumY / valid);
    _gyroBiasZ = (float)(sumZ / valid);
    Serial.printf("[IMU] Gyro bias raw: X=%.1f Y=%.1f Z=%.1f\n", _gyroBiasX, _gyroBiasY, _gyroBiasZ);
  }

  _calibrating = false;
  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.imu.health = IMU_OK;
  portEXIT_CRITICAL(&g_robot.stateMux);
}

void ImuDriver::startAsyncCalibration(uint16_t samples) {
  if (!_ready) return;
  _calibrating = true;
  _calibTarget = max<uint16_t>(50, samples);
  _calibCount = 0;
  _calibSumX = _calibSumY = _calibSumZ = 0.0;

  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.imu.health = IMU_CALIBRATING;
  portEXIT_CRITICAL(&g_robot.stateMux);
}

void ImuDriver::sample() {
  if (g_robot.calibImuReq) {
    g_robot.calibImuReq = false;
    if (_ready || begin(false)) {
      startAsyncCalibration(200);
    }
    return;
  }

  if (!_ready) {
    // Thu khoi tao lai non-blocking moi 3 giay (khong block PID!)
    static uint32_t lastRetryMs = 0;
    uint32_t now = millis();
    if (now - lastRetryMs > 3000) {
      lastRetryMs = now;
      if (begin(true)) {
        // Neu chua tung co gyro bias thi calibrate non-blocking khi xe dung yen
        if (_gyroBiasX == 0.0f && _gyroBiasY == 0.0f && _gyroBiasZ == 0.0f) {
          startAsyncCalibration(150);
        } else {
          portENTER_CRITICAL(&g_robot.stateMux);
          g_robot.imu.health = IMU_OK;
          portEXIT_CRITICAL(&g_robot.stateMux);
        }
      }
    }
    return;
  }

  int16_t rawAx, rawAy, rawAz, rawGx, rawGy, rawGz;
  if (!readRaw(rawAx, rawAy, rawAz, rawGx, rawGy, rawGz)) {
    if (++_errCount >= 10) {
      _ready = false;
      _calibrating = false;
      if (!_missingLogged) {
        Serial.println("[IMU] Mat tin hieu I2C MPU!");
        _missingLogged = true;
      }
      portENTER_CRITICAL(&g_robot.stateMux);
      g_robot.imu.health = IMU_ERR;
      g_robot.imu.hz = 0.0f;
      portEXIT_CRITICAL(&g_robot.stateMux);
    }
    return;
  }
  _errCount = 0;

  // Non-blocking gyro calibration (chi gom mau khi 2 banh dang dung yen!)
  if (_calibrating) {
    float rpmL = 0.0f, rpmR = 0.0f;
    portENTER_CRITICAL(&g_robot.stateMux);
    rpmL = g_robot.motor.rpmL;
    rpmR = g_robot.motor.rpmR;
    portEXIT_CRITICAL(&g_robot.stateMux);

    if (fabsf(rpmL) < 1.0f && fabsf(rpmR) < 1.0f) {
      _calibSumX += (double)rawGx;
      _calibSumY += (double)rawGy;
      _calibSumZ += (double)rawGz;
      if (++_calibCount >= _calibTarget) {
        _gyroBiasX = (float)(_calibSumX / _calibCount);
        _gyroBiasY = (float)(_calibSumY / _calibCount);
        _gyroBiasZ = (float)(_calibSumZ / _calibCount);
        _calibrating = false;
        Serial.printf("[IMU] Async Gyro calib xong: X=%.1f Y=%.1f Z=%.1f\n",
                      _gyroBiasX, _gyroBiasY, _gyroBiasZ);
        portENTER_CRITICAL(&g_robot.stateMux);
        g_robot.imu.health = IMU_OK;
        portEXIT_CRITICAL(&g_robot.stateMux);
      }
    }
    return;
  }

  // Du lieu THO dung truc chip (SI) — TF2 / EKF se xoay qua URDF imu_joint pitch=180deg
  float ax = (float)rawAx * ACC_SCALE;
  float ay = (float)rawAy * ACC_SCALE;
  float az = (float)rawAz * ACC_SCALE;
  float gx = ((float)rawGx - _gyroBiasX) * GYRO_SCALE;
  float gy = ((float)rawGy - _gyroBiasY) * GYRO_SCALE;
  float gz = ((float)rawGz - _gyroBiasZ) * GYRO_SCALE;

  if (!_filterInit) {
    _fax = ax; _fay = ay; _faz = az;
    _fgx = gx; _fgy = gy; _fgz = gz;
    _filterInit = true;
  } else {
    _fax += ACC_ALPHA  * (ax - _fax);
    _fay += ACC_ALPHA  * (ay - _fay);
    _faz += ACC_ALPHA  * (az - _faz);
    _fgx += GYRO_ALPHA * (gx - _fgx);
    _fgy += GYRO_ALPHA * (gy - _fgy);
    _fgz += GYRO_ALPHA * (gz - _fgz);
  }

  _sampleCount++;
  uint32_t now = millis();
  float hz = g_robot.imu.hz;
  if (now - _lastHzMs >= 1000) {
    hz = (float)_sampleCount * 1000.0f / (float)(now - _lastHzMs);
    _sampleCount = 0;
    _lastHzMs = now;
  }

  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.imu.ax = _fax;
  g_robot.imu.ay = _fay;
  g_robot.imu.az = _faz;
  g_robot.imu.gx = (fabsf(_fgx) < GYRO_DEADBAND) ? 0.0f : _fgx;
  g_robot.imu.gy = (fabsf(_fgy) < GYRO_DEADBAND) ? 0.0f : _fgy;
  g_robot.imu.gz = (fabsf(_fgz) < GYRO_DEADBAND) ? 0.0f : _fgz;
  g_robot.imu.sampleMs = now;
  g_robot.imu.fresh = true;
  g_robot.imu.health = IMU_OK;
  g_robot.imu.hz = hz;
  portEXIT_CRITICAL(&g_robot.stateMux);
}
