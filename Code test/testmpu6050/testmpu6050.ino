#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>

#define I2C_SDA 27
#define I2C_SCL 14

MPU6050 mpu(Wire);

// --- THONG SO ---
const float GRAVITY = 9.80665f;
const uint32_t SAMPLE_US = 5000;      // lay mau 200 Hz
const uint32_t PRINT_MS  = 50;        // in log 20 Hz

// Loc thong thap bac 1 (EMA): y += alpha * (x - y)
// fc ~ alpha / (2*pi*dt*(1-alpha)), dt = 5 ms
const float ACC_ALPHA  = 0.20f;       // fc ~ 8 Hz
const float GYRO_ALPHA = 0.30f;       // fc ~ 14 Hz

// Vung chet gyro (rad/s): duoi nguong coi la 0 de giam troi goc khi dung yen
const float GYRO_DEADBAND = 0.005f;

// Dau truc de khop REP-103 (X toi, Y trai, Z len). Doi thanh -1 neu gan nguoc.
// Kiem tra: quay xe NGUOC chieu kim dong ho nhin tu tren xuong -> gyro Z phai DUONG.
const float SIGN_X = 1.0f, SIGN_Y = 1.0f, SIGN_Z = 1.0f;

// --- TRANG THAI BO LOC ---
float fax, fay, faz, fgx, fgy, fgz;
bool filterInit = false;
uint32_t lastSampleUs = 0;
uint32_t lastPrintMs = 0;

void sampleImu() {
  mpu.update();

  // Don vi ROS: m/s^2 va rad/s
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

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  byte status = mpu.begin();
  while (status != 0) {
    // 1 = data qua dai, 2 = NACK dia chi (sai day / sai dia chi 0x68-0x69), 3 = NACK data, 4 = loi khac
    Serial.printf("[LOI] MPU begin() = %d -> kiem tra day SDA(27)/SCL(14), nguon 3.3V, chan AD0\n", status);
    delay(1000);
    status = mpu.begin();
  }

  // Kiem tra loai chip: MPU6500 = 0x70, MPU6050 = 0x68, MPU9250 = 0x71
  Serial.printf("WHO_AM_I = 0x%02X\n", mpu.readData(0x75));

  // Loc nhieu PHAN CUNG (DLPF), phai dat TRUOC khi calibrate
  mpu.writeData(0x1A, 0x03);  // CONFIG: DLPF_CFG=3 -> gyro ~41 Hz
  mpu.writeData(0x1D, 0x03);  // ACCEL_CONFIG2 (chi MPU6500/9250): accel ~44.8 Hz

  Serial.println("Dang calibrate, GIU XE NAM PHANG VA DUNG YEN (tat motor)...");
  delay(1000);
  mpu.calcOffsets();  // sai so tinh gyro + accel (gia dinh Z = +1g)
  Serial.println("Xong!");

  lastSampleUs = micros();
  lastPrintMs = millis();
}

void loop() {
  uint32_t nowUs = micros();
  uint32_t elapsed = (uint32_t)(nowUs - lastSampleUs);

  if (elapsed >= SAMPLE_US) {
    if (elapsed > 5 * SAMPLE_US) lastSampleUs = nowUs;  // tre qua nhieu thi dong bo lai
    else lastSampleUs += SAMPLE_US;                      // giu nhip deu, khong troi
    sampleImu();
  }

  uint32_t nowMs = millis();
  if (nowMs - lastPrintMs >= PRINT_MS && filterInit) {
    lastPrintMs = nowMs;

    float gzOut = (fabsf(fgz) < GYRO_DEADBAND) ? 0.0f : fgz;
    float accNorm = sqrtf(fax * fax + fay * fay + faz * faz);  // dung yen ~ 9.81

    Serial.printf("Accel[m/s2] X=%.2f Y=%.2f Z=%.2f |a|=%.2f || Gyro[rad/s] X=%.4f Y=%.4f Z=%.4f\n",
                  fax, fay, faz, accNorm, fgx, fgy, gzOut);
  }
}
