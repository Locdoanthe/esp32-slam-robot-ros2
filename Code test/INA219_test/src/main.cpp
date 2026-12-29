// 1
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_INA219.h>

#define I2C_SDA 27
#define I2C_SCL 14

Adafruit_INA219 ina219; // Địa chỉ mặc định 0x40

void setup() {
  Serial.begin(115200);

  // Khởi tạo I2C phần cứng trên chân D27 và D14
  Wire.begin(I2C_SDA, I2C_SCL);

  if (!ina219.begin(&Wire)) {
    Serial.println("Khong tim thay INA219! Kiem tra lai day SDA/SCL.");
    while (1) delay(10);
  }
}

void loop() {
  float busVoltage = ina219.getBusVoltage_V();     // Điện áp pin (V) - đo được tới 26V
  float current_mA = ina219.getCurrent_mA();       // Dòng tiêu thụ (mA)
  float power_mW   = ina219.getPower_mW();         // Công suất (mW)

  Serial.printf("Pin: %.2f V | Dong: %.1f mA | Cong suat: %.1f mW\n",
                busVoltage, current_mA, power_mW);
  delay(500);
}