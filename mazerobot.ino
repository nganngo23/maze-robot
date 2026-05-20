#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <VL53L0X.h>

// ============================================================
//  CẤU HÌNH CHÂN PHẦN CỨNG
// ============================================================
#define PWMA    PB8
#define AIN1    PB12
#define AIN2    PB13
#define PWMB    PB9
#define BIN1    PB14
#define BIN2    PB15
#define ENC_L_A PA0
#define ENC_R_A PA6
#define LED_PIN PC13

// ============================================================
//  PWM 12-BIT
// ============================================================
#define PWM_MAX     4095
#define PWM_FREQ_HZ 20000

HardwareTimer *pwmTimer4;
uint32_t channelA, channelB;

void initPWM() {
  TIM_TypeDef *instanceA = (TIM_TypeDef *)pinmap_peripheral(digitalPinToPinName(PWMA), PinMap_PWM);
  pwmTimer4 = new HardwareTimer(instanceA);
  channelA = STM_PIN_CHANNEL(pinmap_function(digitalPinToPinName(PWMA), PinMap_PWM));
  channelB = STM_PIN_CHANNEL(pinmap_function(digitalPinToPinName(PWMB), PinMap_PWM));
  pwmTimer4->setMode(channelA, TIMER_OUTPUT_COMPARE_PWM1, PWMA);
  pwmTimer4->setMode(channelB, TIMER_OUTPUT_COMPARE_PWM1, PWMB);
  pwmTimer4->setOverflow(PWM_FREQ_HZ, HERTZ_FORMAT);
  pwmTimer4->setCaptureCompare(channelA, 0, RESOLUTION_12B_COMPARE_FORMAT);
  pwmTimer4->setCaptureCompare(channelB, 0, RESOLUTION_12B_COMPARE_FORMAT);
  pwmTimer4->resume();
}
inline void setPWM_A(uint16_t val) {
  pwmTimer4->setCaptureCompare(channelA, constrain(val, 0, PWM_MAX), RESOLUTION_12B_COMPARE_FORMAT);
}
inline void setPWM_B(uint16_t val) {
  pwmTimer4->setCaptureCompare(channelB, constrain(val, 0, PWM_MAX), RESOLUTION_12B_COMPARE_FORMAT);
}

// ============================================================
//  TINH CHỈNH BÙ LỆCH
// ============================================================
// MOTOR_SCALE_L: hệ số bù lệch tốc độ motor trái khi di thẳng
//   1.04 = motor trái yếu hơn 4% so với phải
//   Chỉnh giá trị này nếu xe vẫn drift khi di thẳng
#define MOTOR_SCALE_L     1.065f

// BRAKE_RATIO: tỉ lệ tăng phanh motor PHẢI so với TRÁI (0.0 = đều)
//   Xe lệch TRÁI khi phanh → motor phải mạnh hơn → cần phanh phải nhiều hơn
//   Giá trị an toàn: 0.10 → 0.50 (tức 10%→50% mạnh hơn)
//   Bắt đầu 0.20, tăng 0.05 mỗi lần thử
#define BRAKE_RATIO       0.10f   // ← tinh chỉnh giá trị này

// TURN_OFFSET_RIGHT: bù góc rẽ phải (độ)
//   > 0 thêm góc nếu rẽ thiếu | < 0 bớt góc nếu rẽ thừa
#define TURN_OFFSET_RIGHT -3.0f
#define TURN_OFFSET_LEFT  4.0f

// TURN_SCALE_R: hệ số tăng lực motor trái khi quay phải
//   > 1.0 → tăng lực motor trái (nếu quay phải chậm/thiếu)
//   Bắt đầu 1.0, tăng dần 0.05
#define TURN_SCALE_R      0.8f    // ← tinh chỉnh nếu rẽ phải vẫn lệch

// ============================================================
//  CẢM BIẾN LASER
// ============================================================
#define NUM_SENSORS 5
int     xshutPins[NUM_SENSORS] = { PA2, PA3, PA4, PA5, PA8 };
uint8_t addresses[NUM_SENSORS] = { 0x30, 0x31, 0x32, 0x33, 0x34 };
VL53L0X sensors[NUM_SENSORS];

#define IDX_FRONT 0
#define IDX_LEFT  1
#define IDX_FL    2
#define IDX_RIGHT 3
#define IDX_FR    4

// ============================================================
//  CHẾ ĐỘ BÁM TƯỜNG
// ============================================================
int wallMode = 0;
#define BLOCK_DIST 60
#define BLOCK_HOLD 800

// ============================================================
//  THÔNG SỐ CƠ KHÍ
// ============================================================
const int TICKS_PER_CELL  = 1900; // ĐO LẠI: tăng nhiếu xe dừng ngắn, giảm nếu vẫn lố 1500
const int WALL_PRESENT    = 130;
const int WALL_ABSENT     = 160;
const int TARGET_FRONT_DIST = 85;

// ============================================================
//  TỐC ĐỘ & RAMP (giữ nguyên thông số bạn đã chỉnh)
// ============================================================
int  SPEED_MAX  = 4095;
int  SPEED_MIN  = 1500;
int  SPEED_TURN = 1500;

const long RAMP_TICKS  = 210;
const long DECEL_TICKS = 700; // ~35% của 1 ô để giảm tốc sớm

// ============================================================
//  PID (giữ nguyên thông số bạn đã chỉnh)
// ============================================================
float KP_YAW  = 13.0f;
float KP_WALL = 0.60f;
float KD_WALL = 3.0f;
float KI_WALL = 0.00f;
float wallIntegral  = 0;
float lastWallError = 0;
const float INTEGRAL_LIMIT = 30.0f;

// ============================================================
//  TURN SPEED RAMP (giữ nguyên)
// ============================================================
const float TURN_RAMP_DEG  = 15.0f;
const float TURN_DECEL_DEG = 50.0f;
const int   TURN_SPEED_MAX = 1800;
const int   TURN_SPEED_MIN = 850;

// ============================================================
//  BIẾN TOÀN CỤC
// ============================================================
Adafruit_MPU6050 mpu;
volatile long countL = 0, countR = 0;
float yaw = 0, gyroOffsetZ = 0;
unsigned long lastGyroTime;

HardwareTimer *Timer1;
volatile bool ctrlTick = false;
void onTimer1Update() { ctrlTick = true; }

// ============================================================
//  CẢM BIẾN
// ============================================================
uint16_t safeRead(int idx) {
  uint16_t d = sensors[idx].readRangeContinuousMillimeters();
  if (sensors[idx].timeoutOccurred() || d == 0 || d > 8190) return 8190;
  return d;
}
uint16_t sensorCache[NUM_SENSORS];
void readAllSensors() {
  for (int i = 0; i < NUM_SENSORS; i++) sensorCache[i] = safeRead(i);
}

// ============================================================
//  ENCODER
// ============================================================
void readEncL() { countL++; }
void readEncR() { countR++; }
inline long avgTicks() { return (countL + countR) / 2; }

// ============================================================
//  MOTOR
//  Bù lệch tốc độ qua MOTOR_SCALE_L — chỉ áp dụng khi di thẳng
//  Khi quay, tốc độ 2 bên được kiểm soát riêng bởi TURN_SCALE_R
// ============================================================
void setMotors(int speedL, int speedR) {
  // Bù lệch motor trái
  speedL = (int)(speedL * MOTOR_SCALE_L);

  if (speedL >= 0) { digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH); }
  else             { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);  speedL = -speedL; }
  setPWM_A((uint16_t)constrain(speedL, 0, PWM_MAX));

  if (speedR >= 0) { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); }
  else             { digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH); speedR = -speedR; }
  setPWM_B((uint16_t)constrain(speedR, 0, PWM_MAX));
}

// Đặt motor không qua scale — dùng khi quay để kiểm soát chính xác
void setMotorsRaw(int speedL, int speedR) {
  if (speedL >= 0) { digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH); }
  else             { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);  speedL = -speedL; }
  setPWM_A((uint16_t)constrain(speedL, 0, PWM_MAX));

  if (speedR >= 0) { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); }
  else             { digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH); speedR = -speedR; }
  setPWM_B((uint16_t)constrain(speedR, 0, PWM_MAX));
}

void stopMotors() { setPWM_A(0); setPWM_B(0); }

// ============================================================
//  GYRO (khai báo trước brakeMotors)
// ============================================================
void updateYaw() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  unsigned long now = micros();
  if (now <= lastGyroTime) { lastGyroTime = now; return; }
  float dt = (now - lastGyroTime) / 1000000.0f;
  if (dt > 0.1f) { lastGyroTime = now; return; }
  lastGyroTime = now;
  float gz = g.gyro.z - gyroOffsetZ;
  if (abs(gz) < 0.020f) gz = 0.0f;
  if (abs(gz) > 8.0f)   gz = 0.0f;
  yaw += gz * dt * (180.0f / PI);
}

// ============================================================
//  PHANH CÂN BẰNG + YAW-HOLD
//
//  FIX so với code cũ:
//  1. BRAKE_RATIO thay cho BRAKE_BALANCE_OFFSET kiểu tuyệt đối
//     → brakeL = strength * (1 - BRAKE_RATIO)
//     → brakeR = strength * (1 + BRAKE_RATIO)
//     → cả 2 bên LUÔN > 0 bất kể strength bao nhiêu
//  2. Yaw-hold dùng setMotorsRaw để không bị nhân MOTOR_SCALE_L
//     2 lần trong lúc phanh
// ============================================================
void brakeMotors(int hardStrength = 900, int hardMs = 35,
                 int softStrength = 400, int softMs = 25) {
  // Giai đoạn 1: phanh cân bằng
  int brakeL = (int)(hardStrength * (1.0f - BRAKE_RATIO));
  int brakeR = (int)(hardStrength * (1.0f + BRAKE_RATIO));
  setMotorsRaw(-constrain(brakeL, 0, PWM_MAX),
               -constrain(brakeR, 0, PWM_MAX));
  delay(hardMs);

  // Giai đoạn 2: yaw-hold — gyro chống xoay
  float yawAtBrake = yaw;
  unsigned long t  = millis();
  while (millis() - t < (unsigned long)softMs) {
    updateYaw();
    float yawErr = yaw - yawAtBrake;
    float corr   = constrain(yawErr * 180.0f, -500.0f, 500.0f);
    int bL = constrain((int)(softStrength * (1.0f - BRAKE_RATIO) - corr), 0, PWM_MAX);
    int bR = constrain((int)(softStrength * (1.0f + BRAKE_RATIO) + corr), 0, PWM_MAX);
    setMotorsRaw(-bL, -bR);
    delay(2);
  }

  stopMotors();
  delay(120);
}

void brakeLight(int strength = 500, int ms = 15) {
  int brakeL = (int)(strength * (1.0f - BRAKE_RATIO));
  int brakeR = (int)(strength * (1.0f + BRAKE_RATIO));
  setMotorsRaw(-constrain(brakeL, 0, PWM_MAX),
               -constrain(brakeR, 0, PWM_MAX));
  delay(ms);
  stopMotors();
  delay(50);
}

// ============================================================
//  LED
// ============================================================
void blinkMode(int mode) {
  if (mode == 1) {
    digitalWrite(LED_PIN, LOW);  delay(600);
    digitalWrite(LED_PIN, HIGH); delay(200);
  } else if (mode == 2) {
    for (int i = 0; i < 2; i++) {
      digitalWrite(LED_PIN, LOW);  delay(150);
      digitalWrite(LED_PIN, HIGH); delay(150);
    }
  }
}

// ============================================================
//  CHỌN CHẾ ĐỘ BÁM TƯỜNG
// ============================================================
// ============================================================
//  ĐO TICKS_PER_CELL THỰC TẾ
//  Cách dùng: đặt xe ở đầu ô, gọi hàm này, xe chạy thẳng
//  đúng 1 ô (20cm) rồi in ra Serial số ticks đo được.
//  Chỉ dùng 1 lần để hiệu chỉnh, sau đó comment lại.
//
//  Bước 1: Đặt xe sát tường sau của ô xuất phát
//  Bước 2: Mở Serial Monitor 115200
//  Bước 3: Gọi calibrateTicks() trong setup() trước selectWallMode()
//  Bước 4: Đọc giá trị in ra → cập nhật TICKS_PER_CELL
// ============================================================
void calibrateTicks() {
  digitalWrite(LED_PIN, LOW); delay(2000); // chờ 2 giây để đặt xe
  digitalWrite(LED_PIN, HIGH);

  countL = 0; countR = 0;
  unsigned long t = millis();

  // Chạy thẳng với tốc độ thấp cố định trong 1 giây
  // Người dùng dừng xe bằng tay sau đúng 1 ô (20cm)
  // Hoặc dùng cảm biến front nếu có tường phía trước
  setMotors(1200, 1200);

  uint16_t dFront;
  while (true) {
    dFront = safeRead(IDX_FRONT);
    if (dFront <= TARGET_FRONT_DIST) break;   // dừng khi gặp tường
    if (millis() - t > 5000) break;           // timeout 5 giây
  }
  stopMotors();

  long ticksL = countL, ticksR = countR, ticksAvg = (ticksL + ticksR) / 2;

  Serial.println("=== CALIBRATE TICKS_PER_CELL ===");
  Serial.print("Ticks trái  : "); Serial.println(ticksL);
  Serial.print("Ticks phải  : "); Serial.println(ticksR);
  Serial.print("Ticks TB    : "); Serial.println(ticksAvg);
  Serial.println("→ Cập nhật TICKS_PER_CELL = giá trị TB trên");
  Serial.println("================================");

  // Nháy LED báo hoàn thành
  for (int i = 0; i < 5; i++) {
    digitalWrite(LED_PIN, LOW); delay(200);
    digitalWrite(LED_PIN, HIGH); delay(200);
  }
  while (true) delay(1000); // dừng hẳn
}

void selectWallMode() {
  const unsigned long WAIT_MS   = 5000;
  const unsigned long BLINK_INT = 200;
  unsigned long startWait = millis(), lastBlink = millis();
  bool ledState = false;
  unsigned long leftBlockStart = 0, rightBlockStart = 0;
  bool leftBlocking = false, rightBlocking = false;

  while (millis() - startWait < WAIT_MS) {
    if (millis() - lastBlink >= BLINK_INT) {
      lastBlink = millis(); ledState = !ledState;
      digitalWrite(LED_PIN, ledState ? LOW : HIGH);
    }
    uint16_t dL = safeRead(IDX_LEFT), dR = safeRead(IDX_RIGHT);

    if (dL < BLOCK_DIST) {
      if (!leftBlocking) { leftBlocking = true; leftBlockStart = millis(); }
      else if (millis() - leftBlockStart >= BLOCK_HOLD) {
        wallMode = 1; digitalWrite(LED_PIN, HIGH); delay(100);
        blinkMode(1); delay(500); blinkMode(1); return;
      }
    } else { leftBlocking = false; leftBlockStart = 0; }

    if (dR < BLOCK_DIST) {
      if (!rightBlocking) { rightBlocking = true; rightBlockStart = millis(); }
      else if (millis() - rightBlockStart >= BLOCK_HOLD) {
        wallMode = 2; digitalWrite(LED_PIN, HIGH); delay(100);
        blinkMode(2); delay(500); blinkMode(2); return;
      }
    } else { rightBlocking = false; rightBlockStart = 0; }
    delay(10);
  }

  wallMode = 0;
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, LOW); delay(100); digitalWrite(LED_PIN, HIGH); delay(100);
  }
}

// ============================================================
//  CALIBRATE GYRO
// ============================================================
void recalibrateGyro() {
  // Bỏ qua 10 mẫu đầu — gyro còn rung sau phanh
  const int DISCARD = 10;
  const int SAMPLES = 40;          // tăng từ 15 → 40 mẫu
  const float MAX_SPREAD = 0.08f;  // nới từ 0.04 → 0.08 rad/s

  for (int i = 0; i < DISCARD; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    delay(4);
  }

  float sum = 0, minVal = 1e6f, maxVal = -1e6f;
  for (int i = 0; i < SAMPLES; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    float gz = g.gyro.z;
    sum += gz;
    if (gz < minVal) minVal = gz;
    if (gz > maxVal) maxVal = gz;
    delay(4);
  }

  // Chỉ cập nhật khi xe đứng yên thực sự
  if ((maxVal - minVal) < MAX_SPREAD) {
    float newOffset = sum / SAMPLES;
    // Weighted average: tin tưởng mẫu mới hơn (0.5 thay vì 0.3)
    gyroOffsetZ = gyroOffsetZ * 0.5f + newOffset * 0.5f;
  }
  // Dù không cập nhật offset, reset yaw để moveForward bắt đầu sạch
  lastGyroTime = micros();
}

// ============================================================
//  RAMP SPEED
// ============================================================
int computeRampSpeed(long ticksDone, long ticksRemaining) {
  int spd;
  if      (ticksDone      < RAMP_TICKS)  spd = (int)(SPEED_MIN + (float)ticksDone      / RAMP_TICKS  * (SPEED_MAX - SPEED_MIN));
  else if (ticksRemaining < DECEL_TICKS) spd = (int)(SPEED_MIN + (float)ticksRemaining / DECEL_TICKS * (SPEED_MAX - SPEED_MIN));
  else                                   spd = SPEED_MAX;
  return constrain(spd, 0, PWM_MAX);
}

// ============================================================
//  WALL ERROR (giữ nguyên thông số offset bạn đã chỉnh)
// ============================================================
float computeWallError() {
  // ── Thông số đo thực tế theo kích thước xe/ô ────────────────
  // Xe 110mm, ô 200mm → khoảng trống mỗi bên = 45mm
  // Setpoint = khoảng cách sensor tới tường khi xe ở CHÍNH GIỮA
  // Đo thực tế bằng cách đặt xe giữa ô rồi đọc Serial
  // Tạm dùng: 45mm (lý thuyết), chỉnh SETPOINT_SIDE nếu xe lệch
  const int SETPOINT_SIDE  = 78;   // ← đo thực tế, chỉnh giá trị này
  const int SETPOINT_DIAG  = 160;   // ← setpoint sensor chéo khi giữa ô

  // Ngưỡng phát hiện tường: phải lớn hơn setpoint để bắt được khi lệch
  // WALL_DETECT = setpoint + dự phòng lệch tối đa (~30mm)
  const int WALL_DETECT      = SETPOINT_SIDE + 35;   // = 80mm
  const int WALL_DETECT_DIAG = SETPOINT_DIAG + 35;   // = 100mm

  // Bù lệch vị trí sensor trái/phải không đối xứng
  const int OFFSET_LR   = 12;
  const int OFFSET_DIAG = 16;

  uint16_t dL  = sensorCache[IDX_LEFT];
  uint16_t dR  = (sensorCache[IDX_RIGHT] > OFFSET_LR)   ? sensorCache[IDX_RIGHT] - OFFSET_LR   : 0;
  uint16_t dFL = sensorCache[IDX_FL];
  uint16_t dFR = (sensorCache[IDX_FR]    > OFFSET_DIAG) ? sensorCache[IDX_FR]    - OFFSET_DIAG : 0;

  // Phát hiện tường theo ngưỡng mới — bắt được kể cả khi xe lệch xa
  bool wallL  = dL  < WALL_DETECT;
  bool wallR  = dR  < WALL_DETECT;
  bool wallFL = dFL < WALL_DETECT_DIAG;
  bool wallFR = dFR < WALL_DETECT_DIAG;

  float errSide = 0, errDiag = 0;
  bool  hasSide = false, hasDiag = false;

  // Khi có tường 2 bên: bám chính giữa (dL = dR)
  if (wallL && wallR) {
    errSide = (int)dL - (int)dR;
    hasSide = true;
  }
  // Chỉ có tường trái: giữ khoảng cách setpoint
  else if (wallL) {
    errSide = (int)dL - SETPOINT_SIDE;
    hasSide = true;
  }
  // Chỉ có tường phải: giữ khoảng cách setpoint
  else if (wallR) {
    errSide = SETPOINT_SIDE - (int)dR;
    hasSide = true;
  }

  // Sensor chéo bổ sung (phát hiện góc lệch sớm hơn)
  if (wallFL && wallFR) {
    errDiag = (int)dFL - (int)dFR;
    hasDiag = true;
  } else if (wallFL && !wallL) {
    errDiag = (int)dFL - SETPOINT_DIAG;
    hasDiag = true;
  } else if (wallFR && !wallR) {
    errDiag = SETPOINT_DIAG - (int)dFR;
    hasDiag = true;
  }

  if (hasSide && hasDiag) return errSide * 0.65f + errDiag * 0.35f;
  if (hasSide)            return errSide;
  if (hasDiag)            return errDiag * 0.6f;
  return 0.0f;
}

// ============================================================
//  TURN SPEED
// ============================================================
int computeTurnSpeed(float doneDeg, float remainDeg) {
  float ramp  = constrain(doneDeg   / TURN_RAMP_DEG,  0.0f, 1.0f);
  float decel = constrain(remainDeg / TURN_DECEL_DEG, 0.0f, 1.0f);
  return (int)(TURN_SPEED_MIN + min(ramp, decel) * (TURN_SPEED_MAX - TURN_SPEED_MIN));
}

// ============================================================
//  QUAY GÓC
//
//  FIX so với code cũ:
//  Bug cũ: dir=-1 → motorSpeed = -spd (âm)
//    setMotors(-((-spd) + 200), (-spd) - 200)
//    = setMotors(spd-200, -spd-200)  ← cả 2 đều sai hướng!
//
//  Fix: dùng setMotorsRaw với giá trị tuyệt đối rõ ràng:
//    Quay phải: motor trái chạy THUẬN (+), motor phải chạy NGƯỢC (-)
//    TURN_SCALE_R tăng lực motor trái để cân bằng quán tính
// ============================================================
void turnDegrees(float targetAngle) {
  if      (targetAngle < 0) targetAngle += TURN_OFFSET_RIGHT;
  else if (targetAngle > 0) targetAngle += TURN_OFFSET_LEFT;

  if (abs(targetAngle) >= 170.0f) {
    float half = (targetAngle > 0) ? 90.0f : -90.0f;
    turnDegrees(half); delay(80); turnDegrees(half);
    return;
  }

  for (int i = 0; i < 10; i++) { updateYaw(); delay(3); }

  float startYaw  = yaw;
  float targetYaw = yaw + targetAngle;
  int   dir       = (targetAngle > 0) ? 1 : -1;
  wallIntegral = 0; lastWallError = 0;

  unsigned long startTime = millis();
  while (millis() - startTime < 2500UL) {
    if (!ctrlTick) continue;
    ctrlTick = false;

    updateYaw();
    float error     = targetYaw - yaw;
    float doneDeg   = abs(yaw - startYaw);
    float remainDeg = abs(error);
    int   spd       = computeTurnSpeed(doneDeg, remainDeg);

    // Nếu vượt target → phanh ngược nhẹ
    if (error * dir < 0) spd = TURN_SPEED_MIN;

    if (dir > 0) {
      // Quay TRÁI: motor trái ngược (-), motor phải thuận (+)
      setMotorsRaw(-spd, spd);
    } else {
      // Quay PHẢI: motor trái thuận (+), motor phải ngược (-)
      // TURN_SCALE_R bù lệch lực 2 motor khi quay phải
      int spdL = constrain((int)(spd * TURN_SCALE_R), 0, PWM_MAX);
      int spdR = spd;
      if (error * dir < 0) {
        // Phanh ngược khi vượt target
        setMotorsRaw(-spdL, spdR);
      } else {
        setMotorsRaw(spdL, -spdR);
      }
    }

    if (remainDeg < 1.0f) break;
  }

  brakeMotors(1800, 45, 600, 60);
  delay(300);
  recalibrateGyro();
  yaw = 0;

  // ── Căn góc bằng tường sau khi rẽ ──────────────────────────
  // Nếu có tường 2 bên → dùng laser để reset góc thực tế
  // Loại bỏ drift tích lũy bất kể gyro có sai bao nhiêu
  //{
    //readAllSensors();
   // uint16_t dL = sensorCache[IDX_LEFT];
    //uint16_t dR = sensorCache[IDX_RIGHT];
    //uint16_t dFL = sensorCache[IDX_FL];
    //uint16_t dFR = sensorCache[IDX_FR];

    // Nếu có tường 2 bên: căn theo side sensors
    //if (dL < WALL_PRESENT && dR < WALL_PRESENT) {
      //float wallErr = (float)(int(dL) - int(dR));
      // Nếu lệch > 5mm → chỉnh nhẹ tại chỗ
      //if (abs(wallErr) > 5.0f) {
        //int corrSpd = constrain((int)(abs(wallErr) * 8.0f), 0, 400);
        //if (wallErr > 0) setMotorsRaw(-corrSpd,  corrSpd); // xoay phải
        //else             setMotorsRaw( corrSpd, -corrSpd); // xoay trái
        //delay((int)(abs(wallErr) * 1.5f));
        //stopMotors();
        //delay(100);
        //recalibrateGyro();
        //yaw = 0;
      //}
    //}
    // Nếu có tường chéo 2 bên: dùng diagonal sensors
    //else if (dFL < WALL_PRESENT + 30 && dFR < WALL_PRESENT + 30) {
      //float diagErr = (float)(int(dFL) - int(dFR));
      //if (abs(diagErr) > 8.0f) {
        //int corrSpd = constrain((int)(abs(diagErr) * 6.0f), 0, 350);
        //if (diagErr > 0) setMotorsRaw(-corrSpd,  corrSpd);
       // else             setMotorsRaw( corrSpd, -corrSpd);
        //delay((int)(abs(diagErr) * 1.2f));
        //stopMotors();
        //delay(100);
        //recalibrateGyro();
        //yaw = 0;
      //}
    //}
  //}
}

// ============================================================
//  DI THẲNG
// ============================================================
void moveForward(int cells) {
  long targetTicks = (long)cells * TICKS_PER_CELL;
  countL = 0; countR = 0;
  yaw = 0;
  delay(30);
  yaw = 0;
  wallIntegral = 0; lastWallError = 0;

  int baseL = 0, baseR = 0;

  while (true) {
    // Kiểm tra điều kiện dừng NGAY LẬP TỨC không qua ctrlTick
    // → tránh coasting do chờ tick 3ms
    {
      long ticks     = avgTicks();
      long remaining = targetTicks - ticks;
      uint16_t dFront = safeRead(IDX_FRONT);

      if (dFront <= TARGET_FRONT_DIST || remaining <= 0) {
        stopMotors();          // cắt điện ngay
        delay(5);
        brakeMotors(2500, 45, 600, 25);
        recalibrateGyro(); return;
      }
    }

    if (!ctrlTick) continue;
    ctrlTick = false;

    readAllSensors();
    updateYaw();

    long ticks     = avgTicks();
    long remaining = targetTicks - ticks;

    int spd = computeRampSpeed(ticks, remaining);

    bool inRamp   = ticks     < RAMP_TICKS;
    bool inDecel  = remaining < DECEL_TICKS;
    bool inCruise = !inRamp && !inDecel;

    float rampW = inRamp  ? 1.0f - (float)ticks    / RAMP_TICKS
                : inDecel ? 1.0f - (float)remaining / DECEL_TICKS
                :           0.0f;

    float encCorrection = constrain(
      (countL - countR) * (inCruise ? 0.15f : 0.25f) * 16.0f,
      -700.0f, 700.0f);

    float wallError  = computeWallError();
    float dWallError = wallError - lastWallError;

    if (inCruise) wallIntegral = constrain(wallIntegral + wallError, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
    else          wallIntegral *= 0.8f;
    lastWallError = wallError;

    float wallOut = constrain(
      (KP_WALL * wallError + KD_WALL * dWallError + KI_WALL * wallIntegral) * 16.0f,
      -400.0f, 440.0f);

    float targetYaw = constrain(wallOut / 16.0f, -4.0f, 4.0f);
    float yawError  = targetYaw - yaw;

    if (inCruise && sensorCache[IDX_LEFT] < WALL_PRESENT
                 && sensorCache[IDX_RIGHT] < WALL_PRESENT
                 && abs(wallError) < 8)
      yaw *= 0.85f;

    float kYawActive   = inDecel ? KP_YAW * 3.5f : KP_YAW;
    float wallGyroCorr = constrain(yawError * kYawActive * 16.0f, -800.0f, 800.0f);

    float corrTotal = constrain(
      (rampW * encCorrection) + wallGyroCorr,
      -800.0f, 800.0f);

    baseL = constrain((int)(spd - corrTotal), 0, PWM_MAX);
    baseR = constrain((int)(spd + corrTotal), 0, PWM_MAX);
    setMotors(baseL, baseR);
  }

}

// ============================================================
//  CĂN TƯỜNG TRƯỚC
// ============================================================
//void alignToFrontWall() {
  //uint16_t d = safeRead(IDX_FRONT);
  //unsigned long t = millis();

  //if (d > TARGET_FRONT_DIST + 20) {
    //while (millis() - t < 600UL) {
      //d = safeRead(IDX_FRONT);
      //if (d <= TARGET_FRONT_DIST) break;
      //int spd = constrain((int)((d - TARGET_FRONT_DIST) * 24.0f), 600, 1400);
      //setMotors(spd, spd);
      //delay(5);
    //}
  //} else if (d < TARGET_FRONT_DIST - 15) {
    //while (millis() - t < 600UL) {
      //d = safeRead(IDX_FRONT);
      //if (d >= TARGET_FRONT_DIST - 5) break;
      //setMotors(-600, -600);
      //delay(5);
    //}
  //}
  //brakeLight(500, 15);
//}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  pinMode(PA12, OUTPUT); digitalWrite(PA12, LOW); delay(500);
  pinMode(PA12, INPUT);
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT); digitalWrite(LED_PIN, HIGH);
  Wire.begin(); Wire.setClock(400000);

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  initPWM(); stopMotors();

  pinMode(ENC_L_A, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), readEncL, RISING);
  pinMode(ENC_R_A, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), readEncR, RISING);

  for (int i = 0; i < NUM_SENSORS; i++) { pinMode(xshutPins[i], OUTPUT); digitalWrite(xshutPins[i], LOW); }
  delay(100);
  for (int i = 0; i < NUM_SENSORS; i++) {
    digitalWrite(xshutPins[i], HIGH); delay(50);
    sensors[i].setTimeout(500); sensors[i].init();
    sensors[i].setAddress(addresses[i]);
    sensors[i].setMeasurementTimingBudget(20000);
    sensors[i].startContinuous(); delay(50);
  }

  unsigned long wu = millis();
  while (millis() - wu < 300)
    for (int i = 0; i < NUM_SENSORS; i++) sensors[i].readRangeContinuousMillimeters();

  if (!mpu.begin()) {
    while (1) { digitalWrite(LED_PIN, LOW); delay(50); digitalWrite(LED_PIN, HIGH); delay(50); }
  }
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);

  float sum = 0;
  for (int i = 0; i < 500; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    sum += g.gyro.z; delay(4);
  }
  gyroOffsetZ = sum / 500;
  lastGyroTime = micros();

  Timer1 = new HardwareTimer(TIM1);
  Timer1->setOverflow(333, HERTZ_FORMAT);
  Timer1->attachInterrupt(onTimer1Update);
  NVIC_SetPriority(TIM1_UP_IRQn, 1);
  Timer1->resume();

  uint32_t ts = millis();
  while (!Serial && millis() - ts < 3000) {
    digitalWrite(LED_PIN, LOW); delay(100); digitalWrite(LED_PIN, HIGH); delay(100);
  }

  selectWallMode();

  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, LOW); delay(500); digitalWrite(LED_PIN, HIGH); delay(500);
  }
  digitalWrite(LED_PIN, LOW);
  yaw = 0;
}

// ============================================================
//  LOOP CHÍNH
// ============================================================
void loop() {
  readAllSensors();
  bool wallFront = sensorCache[IDX_FRONT] < WALL_PRESENT;
  bool wallLeft  = sensorCache[IDX_LEFT]  < WALL_ABSENT;
  bool wallRight = sensorCache[IDX_RIGHT] < WALL_ABSENT;

  if (wallMode == 1) {
    if (!wallRight) { turnDegrees(-90.0f); moveForward(1); }
    else if (!wallFront) { moveForward(1); }
    else if (!wallLeft)  { turnDegrees(90.0f);  moveForward(1); }
    else                 { turnDegrees(180.0f); moveForward(1); }
    return;
  }
  if (wallMode == 2) {
    if (!wallRight) { turnDegrees(-90.0f); moveForward(1); }
    else if (!wallFront) { moveForward(1); }
    else if (!wallLeft)  { turnDegrees(90.0f);  moveForward(1); }
    else                 { turnDegrees(180.0f); moveForward(1); }
    return;
  }
  // Right-Hand Rule
  if (!wallRight) { turnDegrees(-90.0f); moveForward(1); }
  else if (!wallFront) { moveForward(1); }
  else if (!wallLeft)  { turnDegrees(90.0f);  moveForward(1); }
  else                 { turnDegrees(180.0f); moveForward(1); }
} 