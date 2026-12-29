#include <Arduino.h>
#include <ESP32Encoder.h>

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
#define SLOW_DECAY 1   // 1: slow decay (tuyen tinh hon, hop PID); 0: kieu cu (fast decay)

// --- THONG SO ---
const float TICKS_PER_REV = 1320.0f;  // do thuc te roi sua lai
const float MAX_RPM = 330.0f;         // RPM toi da cua banh (sau hop so)
const unsigned long CONTROL_MS = 50;  // chu ky dieu khien 20Hz
const float RPM_ALPHA = 0.4f;         // he so loc RPM (0..1, cang nho cang muot nhung tre)

// --- DAU: DOI THANH -1 NEU SAI ---
// DIR_x     : dao chieu quay dong co (de lenh duong = xe tien)
// ENC_SIGN_x: dao dau encoder (de RPM duong khi xe tien)
const int DIR_L = 1, ENC_SIGN_L = 1;
const int DIR_R = 1, ENC_SIGN_R = 1;

// --- HE SO PID (chinh qua Serial: p, i, d) ---
float Kp = 0.5f;    // PWM tren moi RPM sai so
float Ki = 2.0f;    // tich phan (theo giay)
float Kd = 0.0f;
float Kff = 255.0f / MAX_RPM;  // feedforward: ~0.77 PWM / RPM

struct Wheel {
  ESP32Encoder enc;
  uint8_t in1, in2;
  int dir, encSign;
  int64_t prevTicks;
  float rpm;       // RPM da loc
  float target;    // RPM muc tieu
  float integ;
  float prevErr;
  int pwm;
  int badCount;
  bool fault;
};

Wheel L, R;
unsigned long lastTime = 0;
int printDiv = 0;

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

void updateWheel(Wheel& w, float dt, const char* name) {
  // 1. Do RPM
  int64_t t = w.enc.getCount() * w.encSign;
  float raw = ((float)(t - w.prevTicks) / TICKS_PER_REV) / dt * 60.0f;
  w.prevTicks = t;
  w.rpm += RPM_ALPHA * (raw - w.rpm);

  // 2. Dung / loi
  if (w.fault || fabsf(w.target) < 1.0f) {
    w.integ = 0;
    w.prevErr = 0;
    w.pwm = 0;
    driveMotor(w, 0);
    return;
  }

  // 3. PID + feedforward
  float err = w.target - w.rpm;
  w.integ += Ki * err * dt;
  w.integ = constrain(w.integ, -150.0f, 150.0f);   // chong bao hoa tich phan
  float d = (err - w.prevErr) / dt;
  w.prevErr = err;

  float out = Kff * w.target + Kp * err + w.integ + Kd * d;
  w.pwm = constrain((int)out, -255, 255);
  driveMotor(w, w.pwm);

  // 4. Bao ve: banh quay NGUOC voi muc tieu > 1s -> nhieu kha nang sai dau encoder
  if (w.target * w.rpm < 0 && fabsf(w.rpm) > 20.0f) {
    if (++w.badCount >= 20) {
      w.fault = true;
      Serial.printf("[LOI] Banh %s quay nguoc voi muc tieu -> DOI ENC_SIGN hoac DIR. Da dung motor.\n", name);
    }
  } else {
    w.badCount = 0;
  }
}

// Lenh Serial (ket thuc bang Enter): v100 | l100 | r100 | s | p0.5 | i2 | d0
void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim();
  if (s.length() == 0) return;
  char c = tolower(s[0]);
  float v = s.substring(1).toFloat();
  switch (c) {
    case 'v': setTarget(L, v); setTarget(R, v); break;   // ca 2 banh
    case 'l': setTarget(L, v); break;
    case 'r': setTarget(R, v); break;
    case 's': setTarget(L, 0); setTarget(R, 0); break;
    case 'p': Kp = v; break;
    case 'i': Ki = v; break;
    case 'd': Kd = v; break;
    default: Serial.println("Lenh: v<rpm> l<rpm> r<rpm> s p<Kp> i<Ki> d<Kd>"); return;
  }
  Serial.printf("# tgtL=%.0f tgtR=%.0f Kp=%.3f Ki=%.3f Kd=%.3f\n", L.target, R.target, Kp, Ki, Kd);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);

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
  L.enc.clearCount();
  R.enc.clearCount();

  setTarget(L, 100.0f);   // muc tieu mac dinh 100 RPM, doi bang lenh Serial
  setTarget(R, 100.0f);

  lastTime = millis();
  Serial.println("San sang. Lenh: v<rpm> l<rpm> r<rpm> s p<Kp> i<Ki> d<Kd>");
}

void loop() {
  handleSerial();

  unsigned long now = millis();
  if (now - lastTime >= CONTROL_MS) {
    float dt = (now - lastTime) / 1000.0f;
    lastTime = now;

    updateWheel(L, dt, "TRAI");
    updateWheel(R, dt, "PHAI");

    if (++printDiv >= 2) {   // in 10Hz, dang label:value cho Serial Plotter
      printDiv = 0;
      Serial.printf("tgtL:%.0f rpmL:%.1f tgtR:%.0f rpmR:%.1f pwmL:%d pwmR:%d\n",
                    L.target, L.rpm, R.target, R.rpm, L.pwm, R.pwm);
    }
  }
}
