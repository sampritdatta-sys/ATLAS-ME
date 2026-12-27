// ATLAS ESP32 Motor PID + MPU6050 IMU Firmware
// Configured for:
//   - Chassis: 2-deck differential drive, 2 mid drive wheels + front & rear casters
//   - Motors : 2x 12V geared brushed DC motors with quadrature encoders
//   - Driver : Cytron MDD10A (PWM + DIR per channel) powered from 3S LiPo (11.1V)
//   - IMU    : MPU6050 on I2C (SDA=21, SCL=22, addr 0x68) — auto-detected, zero extra libs
//   - Serial : USB to Raspberry Pi 5 @ 115200 baud
//
// Serial protocol (newline-terminated CSV):
//   Pi -> ESP32:  V,<linear_x_mps>,<angular_z_radps>\n
//                 R\n   (optional: reset encoder ticks to 0)
//   ESP32 -> Pi:  O,<left_ticks>,<right_ticks>,<gyro_z_radps>\n
//
// IMPORTANT WIRING SAFETY:
//   1. ESP32 GPIO is 3.3V logic. If your encoders output 5V, use a voltage divider
//      (e.g., 10k + 20k) or bidirectional level shifter on ENC_A / ENC_B.
//   2. Tie GND of 3S LiPo / Cytron MDD10A / Buck Converter / ESP32 / Encoders together.
//   3. All 4 encoder pins below (32, 33, 18, 19) support INPUT_PULLUP & interrupts
//      (avoiding GPIOs 34/35 which lack internal pull-ups on ESP32).

#include <Wire.h>

// ---------------- Default Amazon India Hardware Profile ----------------
// Pre-set for the most common Amazon India robotics parts:
//   - Motors : JGB37-520 12V (~110-150 RPM, 1:30 metal gearbox, 11 PPR Hall encoder)
//   - Wheels : 65 mm diameter x 26 mm rubber wheels (radius = 0.0325 m)
//   - Chassis: 2-deck kit, ~220 mm center-to-center wheel separation
//   (If you buy the 1:45 ~70-100 RPM variant, change GEAR_RATIO to 45.0f -> 1980 ticks/rev.)
const float WHEEL_RADIUS = 0.0325f;       // 65 mm wheel diameter / 2
const float WHEEL_SEPARATION = 0.2200f;   // 220 mm left-right wheel center distance
const float GEAR_RATIO = 30.0f;           // JGB37-520 1:30 gearbox (45.0f for 1:45)
const float ENCODER_PPR = 11.0f;          // 11 PPR Hall encoder (motor shaft)
const float TICKS_PER_WHEEL_REV = ENCODER_PPR * GEAR_RATIO * 4.0f;  // 1320 ticks/rev @ 4x

// Flip these to true if a motor spins backward on positive +vx command
const bool INVERT_LEFT_MOTOR = false;
const bool INVERT_RIGHT_MOTOR = false;
const bool INVERT_LEFT_ENC = false;
const bool INVERT_RIGHT_ENC = false;

// ---------------- Tuned PID Gains & Watchdog ----------------
const float KP = 1.800f;
const float KI = 3.200f;
const float KD = 0.080f;
const unsigned long WATCHDOG_MS = 500;    // stop motors if Pi stops sending /cmd_vel

// ---------------- ESP32 Pin Assignments ----------------
// Left motor (Cytron MDD10A Channel 1)
const int L_PWM = 25;
const int L_DIR = 26;
const int L_ENC_A = 32;
const int L_ENC_B = 33;

// Right motor (Cytron MDD10A Channel 2)
const int R_PWM = 27;
const int R_DIR = 14;
const int R_ENC_A = 18;
const int R_ENC_B = 19;

// MPU6050 I2C
const int I2C_SDA = 21;
const int I2C_SCL = 22;
const uint8_t MPU_ADDR = 0x68;
const float GYRO_LSB_PER_DPS = 131.0f;    // +/-250 deg/s full-scale range
const float DEG_TO_RAD_F = 0.0174532925f;

// ---------------- Runtime State ----------------
volatile long leftTicks = 0;
volatile long rightTicks = 0;
long prevLeftTicks = 0;
long prevRightTicks = 0;

float targetLeftRad = 0.0f;
float targetRightRad = 0.0f;
float intL = 0.0f, prevErrL = 0.0f;
float intR = 0.0f, prevErrR = 0.0f;

bool imuPresent = false;
float gyroZBiasRad = 0.0f;
float latestGyroZ = 0.0f;

unsigned long lastCmdMs = 0;
unsigned long lastLoopMs = 0;
unsigned long lastPubMs = 0;

// ---------------- 4x Quadrature Encoder ISRs ----------------
void IRAM_ATTR isrLeftA() {
  int a = digitalRead(L_ENC_A);
  int b = digitalRead(L_ENC_B);
  long d = (a == b) ? 1 : -1;
  leftTicks += INVERT_LEFT_ENC ? -d : d;
}

void IRAM_ATTR isrLeftB() {
  int a = digitalRead(L_ENC_A);
  int b = digitalRead(L_ENC_B);
  long d = (a != b) ? 1 : -1;
  leftTicks += INVERT_LEFT_ENC ? -d : d;
}

void IRAM_ATTR isrRightA() {
  int a = digitalRead(R_ENC_A);
  int b = digitalRead(R_ENC_B);
  long d = (a == b) ? -1 : 1;
  rightTicks += INVERT_RIGHT_ENC ? -d : d;
}

void IRAM_ATTR isrRightB() {
  int a = digitalRead(R_ENC_A);
  int b = digitalRead(R_ENC_B);
  long d = (a != b) ? -1 : 1;
  rightTicks += INVERT_RIGHT_ENC ? -d : d;
}

// ---------------- MPU6050 Low-Level I2C (No external lib needed) ----------------
bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

bool mpuReadGyroZRaw(int16_t &outRaw) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);  // GYRO_ZOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)2) != 2) return false;
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  outRaw = (int16_t)((hi << 8) | lo);
  return true;
}

void initImu() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  if (!mpuWriteReg(0x6B, 0x00)) {  // PWR_MGMT_1: wake up
    imuPresent = false;
    Serial.println("# WARN: MPU6050 not detected on I2C (0x68); using 0.0 gyro Z");
    return;
  }
  mpuWriteReg(0x1B, 0x00);         // GYRO_CONFIG: +/-250 deg/s
  mpuWriteReg(0x1A, 0x03);         // DLPF_CFG: ~42 Hz low-pass filter
  delay(60);

  // Calibrate stationary gyro Z bias (keep robot still at power-on!)
  long sum = 0;
  int okCount = 0;
  for (int i = 0; i < 200; i++) {
    int16_t raw = 0;
    if (mpuReadGyroZRaw(raw)) {
      sum += raw;
      okCount++;
    }
    delay(4);
  }
  if (okCount > 20) {
    float meanRaw = (float)sum / (float)okCount;
    gyroZBiasRad = (meanRaw / GYRO_LSB_PER_DPS) * DEG_TO_RAD_F;
    imuPresent = true;
    Serial.print("# INFO: MPU6050 ready, gyroZ_bias_rad=");
    Serial.println(gyroZBiasRad, 5);
  } else {
    imuPresent = false;
    Serial.println("# WARN: MPU6050 read failed; using 0.0 gyro Z");
  }
}

float readGyroZRad() {
  if (!imuPresent) return 0.0f;
  int16_t raw = 0;
  if (!mpuReadGyroZRaw(raw)) return latestGyroZ;
  float gz = (raw / GYRO_LSB_PER_DPS) * DEG_TO_RAD_F - gyroZBiasRad;
  // Deadband tiny sensor noise while stationary
  return (fabs(gz) < 0.008f) ? 0.0f : gz;
}

// ---------------- Motor Control ----------------
void setMotor(int pwmPin, int dirPin, float cmd, bool invert) {
  float signedCmd = invert ? -cmd : cmd;
  int pwm = constrain((int)fabs(signedCmd), 0, 255);
  digitalWrite(dirPin, signedCmd >= 0.0f ? HIGH : LOW);
  analogWrite(pwmPin, pwm);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(25);

  pinMode(L_PWM, OUTPUT);
  pinMode(L_DIR, OUTPUT);
  pinMode(R_PWM, OUTPUT);
  pinMode(R_DIR, OUTPUT);
  setMotor(L_PWM, L_DIR, 0, INVERT_LEFT_MOTOR);
  setMotor(R_PWM, R_DIR, 0, INVERT_RIGHT_MOTOR);

  pinMode(L_ENC_A, INPUT_PULLUP);
  pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP);
  pinMode(R_ENC_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isrLeftA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(L_ENC_B), isrLeftB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isrRightA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_B), isrRightB, CHANGE);

  initImu();

  lastLoopMs = millis();
  lastPubMs = lastLoopMs;
  lastCmdMs = lastLoopMs;
  Serial.println("# INFO: ATLAS ESP32 firmware ready");
}

void loop() {
  // Parse serial commands from Raspberry Pi 5
  while (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.startsWith("V,")) {
      int c1 = line.indexOf(',');
      int c2 = line.indexOf(',', c1 + 1);
      if (c2 > c1) {
        float vx = line.substring(c1 + 1, c2).toFloat();
        float wz = line.substring(c2 + 1).toFloat();
        targetLeftRad = (vx - wz * WHEEL_SEPARATION * 0.5f) / WHEEL_RADIUS;
        targetRightRad = (vx + wz * WHEEL_SEPARATION * 0.5f) / WHEEL_RADIUS;
        lastCmdMs = millis();
      }
    } else if (line == "R") {
      noInterrupts();
      leftTicks = 0;
      rightTicks = 0;
      interrupts();
      prevLeftTicks = 0;
      prevRightTicks = 0;
      intL = 0; intR = 0; prevErrL = 0; prevErrR = 0;
    }
  }

  unsigned long now = millis();

  // 50 Hz closed-loop PID motor update + watchdog
  if (now - lastLoopMs >= 20) {
    float dt = (now - lastLoopMs) / 1000.0f;
    lastLoopMs = now;

    long tl, tr;
    noInterrupts();
    tl = leftTicks;
    tr = rightTicks;
    interrupts();

    float measL = ((tl - prevLeftTicks) / TICKS_PER_WHEEL_REV) * TWO_PI / dt;
    float measR = ((tr - prevRightTicks) / TICKS_PER_WHEEL_REV) * TWO_PI / dt;
    prevLeftTicks = tl;
    prevRightTicks = tr;

    latestGyroZ = readGyroZRad();

    if (now - lastCmdMs > WATCHDOG_MS) {
      intL = 0; intR = 0; prevErrL = 0; prevErrR = 0;
      setMotor(L_PWM, L_DIR, 0, INVERT_LEFT_MOTOR);
      setMotor(R_PWM, R_DIR, 0, INVERT_RIGHT_MOTOR);
    } else if (fabs(targetLeftRad) < 0.05f && fabs(targetRightRad) < 0.05f) {
      // Clean idle stop with zero hum
      intL = 0; intR = 0; prevErrL = 0; prevErrR = 0;
      setMotor(L_PWM, L_DIR, 0, INVERT_LEFT_MOTOR);
      setMotor(R_PWM, R_DIR, 0, INVERT_RIGHT_MOTOR);
    } else {
      float errL = targetLeftRad - measL;
      float errR = targetRightRad - measR;
      intL = constrain(intL + errL * dt, -8.0f, 8.0f);
      intR = constrain(intR + errR * dt, -8.0f, 8.0f);
      float derL = (errL - prevErrL) / dt;
      float derR = (errR - prevErrR) / dt;
      prevErrL = errL;
      prevErrR = errR;

      float pwmL = (KP * errL + KI * intL + KD * derL) * 18.0f;
      float pwmR = (KP * errR + KI * intR + KD * derR) * 18.0f;
      setMotor(L_PWM, L_DIR, pwmL, INVERT_LEFT_MOTOR);
      setMotor(R_PWM, R_DIR, pwmR, INVERT_RIGHT_MOTOR);
    }
  }

  // 30 Hz telemetry to Raspberry Pi 5
  if (now - lastPubMs >= 33) {
    lastPubMs = now;
    long tl, tr;
    noInterrupts();
    tl = leftTicks;
    tr = rightTicks;
    interrupts();

    Serial.print("O,");
    Serial.print(tl);
    Serial.print(",");
    Serial.print(tr);
    Serial.print(",");
    Serial.println(latestGyroZ, 4);
  }
}
