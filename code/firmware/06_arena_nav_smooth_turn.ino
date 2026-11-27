/**
 * ============================================================================
 * 🐭 AUTONOMOUS MICROMOUSE ARENA NAVIGATION WITH SMOOTH 90° ARC TURNS
 * ============================================================================
 * 
 * Logic & Early Corner Trigger:
 *   1. CORNER FALLING EDGE (Left/Right Sensor reaches Max):
 *      -> The instant side sensor sees wall end / reaches max (> 150mm),
 *         AND front wall is detected ahead (< 180mm),
 *         IMMEDIATELY initiate the smooth 90° arc turn with ZERO delay!
 *   2. FRONT CLEAR (> 180mm):
 *      -> Drive straight at cruise speed.
 *      -> 5-sensor active wall centering (L, FL, FRONT, FR, R) + gyro heading lock.
 *   3. DEAD END (Front, Left & Right all blocked):
 *      -> Execute 180° IN-PLACE U-TURN.
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <esp_arduino_version.h>
#include "soc/gpio_struct.h"
#include "SmoothTurn.h"

// Motor Driver (TB6612FNG)
#define PIN_PWMA 27
#define PIN_AIN1 14
#define PIN_AIN2 26
#define PIN_PWMB 32
#define PIN_BIN1 25
#define PIN_BIN2 33

// Quadrature Encoders
#define PIN_ENC_L_A 34
#define PIN_ENC_L_B 35
#define PIN_ENC_R_A 36
#define PIN_ENC_R_B 39
#define L_ENC_DIR   1
#define R_ENC_DIR  -1

const float CPR_LEFT        = 2788.0f;
const float CPR_RIGHT       = 2788.0f;
const float WHEEL_DIAM_MM   = 33.5f;
const float MM_PER_COUNT    = 3.14159265f * WHEEL_DIAM_MM / CPR_LEFT;

#define PIN_BTN1 13
#define PIN_BTN2 4

#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22

#define NUM_TOF 5
const int TOF_XSHUT_PINS[NUM_TOF]    = {23, 19, 18, 17, 16};
const uint8_t TOF_I2C_ADDRS[NUM_TOF] = {0x30, 0x31, 0x32, 0x33, 0x34};

#define SENS_LEFT   0
#define SENS_FL     1
#define SENS_FRONT  2
#define SENS_FR     3
#define SENS_RIGHT  4

Adafruit_VL53L0X tofSensors[NUM_TOF];
uint16_t tofDistMm[NUM_TOF] = {999, 999, 999, 999, 999};

const int pwmFreq = 5000;
const int pwmResolution = 8;

// Sensor Thresholds (mm)
const uint16_t FRONT_TURN_TRIGGER_MM = 180; // Trigger corner turn early when front wall is ~180mm
const uint16_t FRONT_DIAG_TRIGGER_MM = 110; // Trigger corner turn early if diagonal wall < 110mm
const uint16_t SIDE_OPEN_THRESHOLD_MM  = 150; // Opening if side distance > 150mm (or 999 max)
const uint16_t NOMINAL_SIDE_DIST_MM    = 84;  // Center distance in 168mm corridor

uint16_t prevDistL = 999;
uint16_t prevDistR = 999;

int         CRUISE_PWM         = 60;
const float KP_WALL_CENTER     = 0.38f;
const float KD_WALL_CENTER     = 0.08f;
const float KP_GYRO_HEADING    = 2.60f;
const float KD_GYRO_RATE       = 0.50f;

volatile int32_t encLeftTicks  = 0;
volatile int32_t encRightTicks = 0;
volatile uint8_t leftEncState  = 0;
volatile uint8_t rightEncState = 0;

float gyroZOffset       = 0.0f;
float currentYawDeg     = 0.0f;
float targetHeadingDeg  = 0.0f;
unsigned long lastGyroMicros = 0;

bool botRunning = false;
float lastWallError = 0.0f;

static const int8_t QDEC[16] = {
   0, -1,  1,  2,
   1,  0,  2, -1,
  -1,  2,  0,  1,
   2,  1, -1,  0
};

static inline uint8_t IRAM_ATTR readEncPins(uint8_t pinA, uint8_t pinB) {
    uint32_t in = GPIO.in1.val;
    return (((in >> (pinA - 32)) & 1) << 1) | ((in >> (pinB - 32)) & 1);
}

void IRAM_ATTR isrEncLeft() {
    uint8_t s = readEncPins(PIN_ENC_L_A, PIN_ENC_L_B);
    int8_t d = QDEC[(leftEncState << 2) | s];
    if (d != 2) encLeftTicks += d * L_ENC_DIR;
    leftEncState = s;
}

void IRAM_ATTR isrEncRight() {
    uint8_t s = readEncPins(PIN_ENC_R_A, PIN_ENC_R_B);
    int8_t d = QDEC[(rightEncState << 2) | s];
    if (d != 2) encRightTicks += d * R_ENC_DIR;
    rightEncState = s;
}

inline void pwmWriteL(uint32_t val) {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcWrite(PIN_PWMA, val);
#else
    ledcWrite(0, val);
#endif
}

inline void pwmWriteR(uint32_t val) {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcWrite(PIN_PWMB, val);
#else
    ledcWrite(1, val);
#endif
}

void initMotors() {
    pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);

#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcAttach(PIN_PWMA, pwmFreq, pwmResolution);
    ledcAttach(PIN_PWMB, pwmFreq, pwmResolution);
#else
    ledcSetup(0, pwmFreq, pwmResolution); ledcAttachPin(PIN_PWMA, 0);
    ledcSetup(1, pwmFreq, pwmResolution); ledcAttachPin(PIN_PWMB, 1);
#endif
}

void setMotorLeft(int speed) {
    speed = constrain(speed, -255, 255);
    if (speed > 0)      { digitalWrite(PIN_AIN1, LOW);  digitalWrite(PIN_AIN2, HIGH); pwmWriteL(speed); }
    else if (speed < 0) { digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW);  pwmWriteL(-speed); }
    else                { digitalWrite(PIN_AIN1, LOW);  digitalWrite(PIN_AIN2, LOW);  pwmWriteL(0); }
}

void setMotorRight(int speed) {
    speed = constrain(speed, -255, 255);
    if (speed > 0)      { digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, LOW);  pwmWriteR(speed); }
    else if (speed < 0) { digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, HIGH); pwmWriteR(-speed); }
    else                { digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, LOW);  pwmWriteR(0); }
}

void stopMotors() {
    digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH); pwmWriteL(255);
    digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH); pwmWriteR(255);
    delay(10);
    setMotorLeft(0); setMotorRight(0);
}

#define MPU6050_ADDR 0x68

void initMPU6050() {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x6B); Wire.write(0x00);
    Wire.endTransmission(true);

    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1B); Wire.write(0x08);
    Wire.endTransmission(true);
    delay(50);

    long sum = 0;
    for (int i = 0; i < 400; i++) {
        Wire.beginTransmission(MPU6050_ADDR);
        Wire.write(0x47);
        Wire.endTransmission(false);
        Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)2, (uint8_t)true);
        if (Wire.available() >= 2) {
            int16_t rz = (Wire.read() << 8) | Wire.read();
            sum += rz;
        }
        delay(2);
    }
    gyroZOffset = (float)sum / 400.0f;
    lastGyroMicros = micros();
}

float readGyroZRate() {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x47);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)2, (uint8_t)true);
    if (Wire.available() >= 2) {
        int16_t rz = (Wire.read() << 8) | Wire.read();
        return (float)(rz - gyroZOffset) / 65.5f;
    }
    return 0.0f;
}

void updateYaw() {
    unsigned long now = micros();
    float dt = (now - lastGyroMicros) * 1e-6f;
    lastGyroMicros = now;
    if (dt > 0.05f) dt = 0.05f;

    float rate = readGyroZRate();
    if (fabsf(rate) > 0.2f) {
        currentYawDeg += rate * dt;
    }
}

void initToFSensors() {
    for (int i = 0; i < NUM_TOF; i++) {
        pinMode(TOF_XSHUT_PINS[i], OUTPUT);
        digitalWrite(TOF_XSHUT_PINS[i], LOW);
    }
    delay(10);

    for (int i = 0; i < NUM_TOF; i++) {
        digitalWrite(TOF_XSHUT_PINS[i], HIGH);
        delay(10);
        if (tofSensors[i].begin(TOF_I2C_ADDRS[i], false, &Wire)) {
            tofSensors[i].setMeasurementTimingBudgetMicroSeconds(20000);
            tofSensors[i].startRangeContinuous();
        }
    }
}

void readAllToFSensors() {
    for (int i = 0; i < NUM_TOF; i++) {
        uint16_t d = tofSensors[i].readRangeResult();
        tofDistMm[i] = (d == 0 || d > 8000) ? 999 : d;
    }
}

static float hal_getGyroZ() { return readGyroZRate(); }
static void hal_getEncoders(int32_t *l, int32_t *r) {
    noInterrupts(); *l = encLeftTicks; *r = encRightTicks; interrupts();
}
static void hal_setMotors(float pwmL, float pwmR) {
    setMotorLeft((int)(pwmL * 255.0f));
    setMotorRight((int)(pwmR * 255.0f));
}
static void hal_getSideDistances(float *distL, float *distR) {
    *distL = (float)tofDistMm[SENS_LEFT];
    *distR = (float)tofDistMm[SENS_RIGHT];
}

SmoothTurnHAL smoothHAL = {
    .getGyroZ_degPerSec = hal_getGyroZ,
    .getEncoderCounts   = hal_getEncoders,
    .setMotorPWM        = hal_setMotors,
    .getSideDistancesMm = hal_getSideDistances
};

SmoothTurnConfig turnCfg;
SmoothTurnController turnController(smoothHAL, SmoothTurnController::getDefaultConfig());

void executeUTurn180() {
    Serial.println("\n🔄 [NAV] DEAD END -> 180° U-Turn...");
    stopMotors(); delay(60);
    updateYaw();
    float startYaw = currentYawDeg;
    unsigned long startTime = millis();

    while (millis() - startTime < 2000) {
        updateYaw();
        float turned = currentYawDeg - startYaw;
        if (turned <= -176.0f || turned >= 176.0f) break;
        int spd = (fabsf(turned) > 140.0f) ? 55 : 80;
        setMotorLeft(spd); setMotorRight(-spd);
        delay(2);
    }
    stopMotors(); delay(80);
    updateYaw();
    targetHeadingDeg = currentYawDeg;
}

void driveStraightStep() {
    updateYaw();

    uint16_t distL     = tofDistMm[SENS_LEFT];
    uint16_t distFL    = tofDistMm[SENS_FL];
    uint16_t distFR    = tofDistMm[SENS_FR];
    uint16_t distR     = tofDistMm[SENS_RIGHT];

    float headingError = targetHeadingDeg - currentYawDeg;
    float gyroRate = readGyroZRate();
    float gyroSteer = (KP_GYRO_HEADING * headingError) - (KD_GYRO_RATE * gyroRate);

    float wallSteer = 0.0f;
    bool hasWallL = (distL < SIDE_OPEN_THRESHOLD_MM);
    bool hasWallR = (distR < SIDE_OPEN_THRESHOLD_MM);

    if (hasWallL && hasWallR) {
        float wallError = (float)distL - (float)distR;
        float dWall = (wallError - lastWallError);
        lastWallError = wallError;
        wallSteer = (KP_WALL_CENTER * wallError) + (KD_WALL_CENTER * dWall);
    } else if (hasWallL) {
        float wallError = (float)distL - (float)NOMINAL_SIDE_DIST_MM;
        wallSteer = KP_WALL_CENTER * wallError;
    } else if (hasWallR) {
        float wallError = (float)NOMINAL_SIDE_DIST_MM - (float)distR;
        wallSteer = KP_WALL_CENTER * wallError;
    } else {
        lastWallError = 0.0f;
    }

    if (distFL < FRONT_DIAG_TRIGGER_MM) wallSteer += 15.0f;
    if (distFR < FRONT_DIAG_TRIGGER_MM) wallSteer -= 15.0f;

    float totalSteer = constrain(gyroSteer + wallSteer, -60.0f, 60.0f);
    setMotorLeft(constrain((int)(CRUISE_PWM - totalSteer), 25, 200));
    setMotorRight(constrain((int)(CRUISE_PWM + totalSteer), 25, 200));
}

void processNavigation() {
    readAllToFSensors();

    uint16_t distL     = tofDistMm[SENS_LEFT];
    uint16_t distFL    = tofDistMm[SENS_FL];
    uint16_t distFront = tofDistMm[SENS_FRONT];
    uint16_t distFR    = tofDistMm[SENS_FR];
    uint16_t distR     = tofDistMm[SENS_RIGHT];

    bool leftWallOpened  = (prevDistL < 140) && (distL > SIDE_OPEN_THRESHOLD_MM);
    bool rightWallOpened = (prevDistR < 140) && (distR > SIDE_OPEN_THRESHOLD_MM);

    bool leftIsOpen  = (distL > SIDE_OPEN_THRESHOLD_MM);
    bool rightIsOpen = (distR > SIDE_OPEN_THRESHOLD_MM);
    bool frontIsBlocked = (distFront < FRONT_TURN_TRIGGER_MM) || 
                          (distFL < FRONT_DIAG_TRIGGER_MM) || 
                          (distFR < FRONT_DIAG_TRIGGER_MM);

    if (leftIsOpen && (leftWallOpened || distFront < FRONT_TURN_TRIGGER_MM || distFL < FRONT_DIAG_TRIGGER_MM)) {
        Serial.printf("\n↪️ [CORNER DETECTED] Left reached MAX (%dmm) & Front=%dmm -> Starting Smooth LEFT Turn NOW!\n", distL, distFront);
        turnController.executeSmoothTurnBlocking(TURN_DIR_LEFT, delay);
        updateYaw();
        targetHeadingDeg = currentYawDeg;
        prevDistL = 999;
        prevDistR = 999;
        return;
    }

    if (rightIsOpen && (rightWallOpened || distFront < FRONT_TURN_TRIGGER_MM || distFR < FRONT_DIAG_TRIGGER_MM)) {
        Serial.printf("\n↩️ [CORNER DETECTED] Right reached MAX (%dmm) & Front=%dmm -> Starting Smooth RIGHT Turn NOW!\n", distR, distFront);
        turnController.executeSmoothTurnBlocking(TURN_DIR_RIGHT, delay);
        updateYaw();
        targetHeadingDeg = currentYawDeg;
        prevDistL = 999;
        prevDistR = 999;
        return;
    }

    if (frontIsBlocked && !leftIsOpen && !rightIsOpen) {
        executeUTurn180();
        prevDistL = 999;
        prevDistR = 999;
        return;
    }

    driveStraightStep();
    prevDistL = distL;
    prevDistR = distR;
}

void setup() {
    Serial.begin(115200);
    delay(500);

    pinMode(PIN_BTN1, INPUT_PULLUP);
    pinMode(PIN_BTN2, INPUT_PULLUP);

    initMotors();
    stopMotors();

    pinMode(PIN_ENC_L_A, INPUT); pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT); pinMode(PIN_ENC_R_B, INPUT);
    leftEncState  = readEncPins(PIN_ENC_L_A, PIN_ENC_L_B);
    rightEncState = readEncPins(PIN_ENC_R_A, PIN_ENC_R_B);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrEncLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrEncLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrEncRight, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrEncRight, CHANGE);

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(400000);

    initMPU6050();
    initToFSensors();

    turnCfg = SmoothTurnController::getDefaultConfig();
    turnCfg.targetLinearVel  = 220.0f;
    turnCfg.turnRadiusMm     = 80.0f;
    turnCfg.wheelBaseMm      = 75.0f;
    turnCfg.maxAngularAccel  = 1300.0f;
    turnCfg.entryOffsetMm    = 0.0f;
    turnCfg.exitOffsetMm     = 4.0f;
    turnController.init(turnCfg);

    updateYaw();
    targetHeadingDeg = currentYawDeg;
}

void loop() {
    if (digitalRead(PIN_BTN1) == LOW) {
        delay(50);
        if (digitalRead(PIN_BTN1) == LOW) {
            while (digitalRead(PIN_BTN1) == LOW) delay(10);
            delay(200);
            botRunning = !botRunning;
            if (botRunning) {
                updateYaw();
                targetHeadingDeg = currentYawDeg;
            } else {
                stopMotors();
            }
        }
    }

    if (digitalRead(PIN_BTN2) == LOW) {
        delay(50);
        if (digitalRead(PIN_BTN2) == LOW) {
            while (digitalRead(PIN_BTN2) == LOW) delay(10);
            delay(100);
            currentYawDeg = 0.0f;
            targetHeadingDeg = 0.0f;
            noInterrupts();
            encLeftTicks = 0; encRightTicks = 0;
            interrupts();
        }
    }

    if (botRunning) {
        processNavigation();
        delay(3);
    } else {
        stopMotors();
    }
}
