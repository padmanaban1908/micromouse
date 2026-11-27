// ============================================================================
//  90 DEG TURN (spin in place, soft start + slow-down)   (ESP32 Arduino core 3.x & 2.x)
//  BTN1 (GPIO13) -> turn 90 LEFT      BTN2 (GPIO4) -> turn 90 RIGHT
//  Serial Monitor (115200):
//     l / r      -> turn left / right
//     993        -> type a number (above 500) to change the counts
//     p80        -> change the turning PWM (max speed of the turn)
//     m45        -> change the minimum PWM used while slowing down
//  Any button pressed during the turn = emergency stop.
// ============================================================================
#include <Arduino.h>
#include "soc/gpio_struct.h"
#include <esp_arduino_version.h>

// ---------------- PINS ----------------
#define PWMA 27
#define AIN1 14
#define AIN2 26
#define PWMB 32
#define BIN1 25
#define BIN2 33

#define L_ENC_A 34
#define L_ENC_B 35
#define R_ENC_A 36
#define R_ENC_B 39
#define L_ENC_DIR  1
#define R_ENC_DIR -1

#define BTN1 13
#define BTN2 4

// ---------------- TURN SETTINGS ----------------
int32_t TURN_COUNTS_L = 1320;           // left wheel counts for 90 deg  (1241 reduced by 20%)
int32_t TURN_COUNTS_R = 1320;           // right wheel counts for 90 deg
int     TURN_PWM      = 80;            // top PWM during the turn (0-255)
int     MIN_TURN_PWM  = 45;            // lowest PWM while slowing down (raise it if a wheel stalls)

const int   RAMP_UP_MS     = 250;      // soft start time
const float RAMP_DOWN_CNT  = 400.0f;   // slow down over the last 400 counts

const int pwmFreq = 5000;
const int pwmResolution = 8;

// ---------------- ENCODERS ----------------
volatile int32_t leftCount = 0, rightCount = 0;
volatile uint8_t leftState = 0, rightState = 0;

static const int8_t QDEC[16] = {
   0, -1,  1,  2,
   1,  0,  2, -1,
  -1,  2,  0,  1,
   2,  1, -1,  0
};

static inline uint8_t IRAM_ATTR readAB(uint8_t pinA, uint8_t pinB) {
  uint32_t in = GPIO.in1.val;
  return (((in >> (pinA - 32)) & 1) << 1) | ((in >> (pinB - 32)) & 1);
}

void IRAM_ATTR leftEncoderISR() {
  uint8_t s = readAB(L_ENC_A, L_ENC_B);
  int8_t d = QDEC[(leftState << 2) | s];
  if (d != 2) leftCount += d * L_ENC_DIR;
  leftState = s;
}

void IRAM_ATTR rightEncoderISR() {
  uint8_t s = readAB(R_ENC_A, R_ENC_B);
  int8_t d = QDEC[(rightState << 2) | s];
  if (d != 2) rightCount += d * R_ENC_DIR;
  rightState = s;
}

void readCounts(int32_t &l, int32_t &r) {
  noInterrupts(); l = leftCount; r = rightCount; interrupts();
}

// ---------------- MOTORS ----------------
// Dual compatibility helper for ESP32 Arduino Core 2.x and 3.x
inline void pwmWriteLeft(uint32_t val) {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
  ledcWrite(PWMA, val);
#else
  ledcWrite(0, val);
#endif
}

inline void pwmWriteRight(uint32_t val) {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
  ledcWrite(PWMB, val);
#else
  ledcWrite(1, val);
#endif
}

void setupMotors() {
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);

#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
  ledcAttach(PWMA, pwmFreq, pwmResolution);
  ledcAttach(PWMB, pwmFreq, pwmResolution);
#else
  ledcSetup(0, pwmFreq, pwmResolution); ledcAttachPin(PWMA, 0);
  ledcSetup(1, pwmFreq, pwmResolution); ledcAttachPin(PWMB, 1);
#endif
}

void setMotorLeft(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0)      { digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH); pwmWriteLeft(speed); }
  else if (speed < 0) { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);  pwmWriteLeft(-speed); }
  else                { digitalWrite(AIN1, LOW);  digitalWrite(AIN2, LOW);  pwmWriteLeft(0); }
}

void setMotorRight(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0)      { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);  pwmWriteRight(speed); }
  else if (speed < 0) { digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH); pwmWriteRight(-speed); }
  else                { digitalWrite(BIN1, LOW);  digitalWrite(BIN2, LOW);  pwmWriteRight(0); }
}

void brakeLeft()  { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH); pwmWriteLeft(255); }
void brakeRight() { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH); pwmWriteRight(255); }
void stopMotors() { setMotorLeft(0); setMotorRight(0); }

// ---------------- SOFT START + SLOW DOWN ----------------
// prog = counts already travelled, target = counts wanted, el = ms since the turn started
int rampPwm(int32_t prog, int32_t target, uint32_t el) {
  float up = 0.4f + 0.6f * ((float)el / RAMP_UP_MS);              // soft start
  if (up > 1.0f) up = 1.0f;
  float down = (float)(target - prog) / RAMP_DOWN_CNT;            // slow down near the end
  if (down > 1.0f) down = 1.0f;
  float k = fminf(up, down);
  int pwm = (int)(TURN_PWM * k);
  return pwm < MIN_TURN_PWM ? MIN_TURN_PWM : pwm;
}

// ---------------- 90 DEG TURN ----------------
// left turn : left wheel backward, right wheel forward
// right turn: left wheel forward,  right wheel backward
void runTurn(bool leftTurn) {
  const int dirL = leftTurn ? -1 : +1;
  const int dirR = -dirL;

  Serial.printf("\n>>> TURN %s 90 deg | target L %ld  R %ld counts | PWM %d (min %d)\n",
                leftTurn ? "LEFT" : "RIGHT", (long)TURN_COUNTS_L, (long)TURN_COUNTS_R, TURN_PWM, MIN_TURN_PWM);

  int32_t l0, r0;
  readCounts(l0, r0);

  bool doneL = false, doneR = false;
  bool ok = true;
  uint32_t t0 = millis();

  while (!(doneL && doneR)) {
    uint32_t el = millis() - t0;

    if (digitalRead(BTN1) == LOW || digitalRead(BTN2) == LOW) { Serial.println("*** EMERGENCY STOP ***"); ok = false; break; }
    if (el > 6000) { Serial.println("*** TIMEOUT - wheels did not reach the target ***"); ok = false; break; }

    int32_t l, r;
    readCounts(l, r);
    int32_t progL = (l - l0) * dirL;       // counts travelled in the commanded direction
    int32_t progR = (r - r0) * dirR;

    // safety: after 1 s both wheels should have moved
    if (el > 1000 && progL < 50 && progR < 50) {
      Serial.println("*** STOP: wheels not turning as commanded. Check encoder DIR signs / wiring. ***");
      ok = false;
      break;
    }

    if (!doneL && progL >= TURN_COUNTS_L) { doneL = true; brakeLeft(); }
    if (!doneR && progR >= TURN_COUNTS_R) { doneR = true; brakeRight(); }

    if (!doneL) setMotorLeft (dirL * rampPwm(progL, TURN_COUNTS_L, el));
    if (!doneR) setMotorRight(dirR * rampPwm(progR, TURN_COUNTS_R, el));
  }

  brakeLeft(); brakeRight();
  delay(400);                              // let the robot settle, then read the final counts
  stopMotors();

  if (ok) {
    int32_t l, r;
    readCounts(l, r);
    int32_t fL = (l - l0) * dirL;
    int32_t fR = (r - r0) * dirR;
    Serial.printf("DONE. L %ld counts (overshoot %+ld) | R %ld counts (overshoot %+ld)\n",
                  (long)fL, (long)(fL - TURN_COUNTS_L), (long)fR, (long)(fR - TURN_COUNTS_R));
    Serial.println("Measure the real angle on the floor, then type the new counts:");
    Serial.println("  new counts = counts x 90 / real_angle   (e.g. 993 x 90 / 95 = 941)");
  }
  Serial.println("Ready: BTN1 / l = left, BTN2 / r = right");
}

// ---------------- SETUP / LOOP ----------------
void waitRelease(int pin) {
  while (digitalRead(pin) == LOW) delay(10);
  delay(50);
}

void setup() {
  Serial.begin(115200);
  pinMode(BTN1, INPUT_PULLUP);
  pinMode(BTN2, INPUT_PULLUP);

  setupMotors();
  stopMotors();

  pinMode(L_ENC_A, INPUT); pinMode(L_ENC_B, INPUT);
  pinMode(R_ENC_A, INPUT); pinMode(R_ENC_B, INPUT);
  leftState  = readAB(L_ENC_A, L_ENC_B);
  rightState = readAB(R_ENC_A, R_ENC_B);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(L_ENC_B), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), rightEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_B), rightEncoderISR, CHANGE);

  Serial.println("\n=== 90 DEG TURN (993 counts, PWM 80) ===");
  Serial.println("BTN1 = turn LEFT 90  | BTN2 = turn RIGHT 90  | any button during a turn = STOP");
  Serial.println("Serial: l / r | number (e.g. 950) = new counts | p80 = turn PWM | m45 = minimum PWM");
}

void loop() {
  if (digitalRead(BTN1) == LOW) {
    delay(50);
    if (digitalRead(BTN1) == LOW) { waitRelease(BTN1); delay(500); runTurn(true); }
  } else if (digitalRead(BTN2) == LOW) {
    delay(50);
    if (digitalRead(BTN2) == LOW) { waitRelease(BTN2); delay(500); runTurn(false); }
  }

  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "l") runTurn(true);
    else if (cmd == "r") runTurn(false);
    else if (cmd.startsWith("p") && cmd.substring(1).toInt() > 0) {
      TURN_PWM = constrain(cmd.substring(1).toInt(), 30, 255);
      Serial.printf("TURN_PWM set to %d\n", TURN_PWM);
    }
    else if (cmd.startsWith("m") && cmd.substring(1).toInt() > 0) {
      MIN_TURN_PWM = constrain(cmd.substring(1).toInt(), 20, 150);
      Serial.printf("MIN_TURN_PWM set to %d\n", MIN_TURN_PWM);
    }
    else if (cmd.toInt() > 500) {
      TURN_COUNTS_L = TURN_COUNTS_R = cmd.toInt();
      Serial.printf("TURN_COUNTS set to %ld\n", (long)TURN_COUNTS_L);
    }
  }
}
