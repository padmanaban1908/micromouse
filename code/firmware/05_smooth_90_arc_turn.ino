/**
 * ============================================================================
 * 🐭 AUTONOMOUS MICROMOUSE: 90-DEGREE SMOOTH CONTINUOUS ARC TURN
 * ============================================================================
 * Features:
 * - Executes continuous 90° arc turns (Left / Right) at 400 mm/s without stopping.
 * - Symmetrical trapezoidal/triangular angular velocity profile.
 * - Entry straight lead-in with wall centering -> Smooth Arc -> Exit straight.
 * - Hardware Abstraction Layer (HAL) bound to ESP32 TB6612, MPU6050, and Encoders.
 *
 * Controls:
 * - Press BTN1 (GPIO13) -> Execute 90° Smooth LEFT Turn
 * - Press BTN2 (GPIO4)  -> Execute 90° Smooth RIGHT Turn
 * - Serial Monitor: send 'l' or 'r'
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "motors.h"
#include "encoders.h"
#include "imu.h"
#include "tof.h"
#include "SmoothTurn.h"

// Instantiate Global Encoders & Gyro state variables
volatile int32_t encLeftTicks  = 0;
volatile int32_t encRightTicks = 0;
volatile uint8_t leftEncState  = 0;
volatile uint8_t rightEncState = 0;

float gyroZOffset = 0.0f;
float currentYawDeg = 0.0f;
unsigned long lastGyroMicros = 0;

Adafruit_VL53L0X tofSensors[NUM_TOF];
uint16_t tofDistMm[NUM_TOF] = {999, 999, 999, 999, 999};

// Encoder ISRs
void IRAM_ATTR isrLeft() {
    uint8_t s = readEncAB(PIN_ENC_L_A, PIN_ENC_L_B);
    int8_t d = QDEC_TABLE[(leftEncState << 2) | s];
    if (d != 2) encLeftTicks += d * L_ENC_DIR;
    leftEncState = s;
}

void IRAM_ATTR isrRight() {
    uint8_t s = readEncAB(PIN_ENC_R_A, PIN_ENC_R_B);
    int8_t d = QDEC_TABLE[(rightEncState << 2) | s];
    if (d != 2) encRightTicks += d * R_ENC_DIR;
    rightEncState = s;
}

// ============================================================================
// HARDWARE ABSTRACTION LAYER (HAL) BINDINGS
// ============================================================================

static float hal_getGyroZ() {
    return readGyroZRate(); // From imu.h in deg/s
}

static void hal_getEncoders(int32_t *l, int32_t *r) {
    noInterrupts();
    *l = encLeftTicks;
    *r = encRightTicks;
    interrupts();
}

static void hal_setMotors(float pwmL, float pwmR) {
    // Map normalized [-1.0f, +1.0f] to [-255, 255] PWM
    int speedL = (int)(pwmL * 255.0f);
    int speedR = (int)(pwmR * 255.0f);
    setMotorLeft(speedL);
    setMotorRight(speedR);
}

static void hal_getSideDistances(float *distL, float *distR) {
    // Read cached or immediate ToF distances
    *distL = (float)tofDistMm[SENS_LEFT];
    *distR = (float)tofDistMm[SENS_RIGHT];
}

// Controller Instances
SmoothTurnHAL turnHAL = {
    .getGyroZ_degPerSec = hal_getGyroZ,
    .getEncoderCounts   = hal_getEncoders,
    .setMotorPWM        = hal_setMotors,
    .getSideDistancesMm = hal_getSideDistances
};

SmoothTurnController turnController(turnHAL, SmoothTurnController::getDefaultConfig());

// ============================================================================
// SETUP & LOOP
// ============================================================================

void setup() {
    Serial.begin(115200);
    delay(500);

    Serial.println("\n=======================================================");
    Serial.println("  🐭 MICROMOUSE: SMOOTH 90-DEGREE CONTINUOUS ARC TURN  ");
    Serial.println("=======================================================");

    pinMode(PIN_BTN1, INPUT_PULLUP);
    pinMode(PIN_BTN2, INPUT_PULLUP);

    initMotors();
    stopMotors();

    initEncoders();
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRight, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrRight, CHANGE);

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(400000);

    initMPU6050();

    // Configure Smooth Turn Parameters
    SmoothTurnConfig cfg = SmoothTurnController::getDefaultConfig();
    cfg.targetLinearVel  = 400.0f;   // 400 mm/s constant forward cruise
    cfg.turnRadiusMm     = 85.0f;    // 85 mm arc radius
    cfg.wheelBaseMm      = 75.0f;    // 75 mm wheel-to-wheel track width
    cfg.maxAngularAccel  = 2200.0f;  // 2200 deg/s^2 smooth trapezoidal ramp
    cfg.entryOffsetMm    = 5.0f;     // 5 mm lead-in straight
    cfg.exitOffsetMm     = 5.0f;     // 5 mm lead-out straight
    cfg.leftTurnTrimDeg  = 0.0f;     // Empirical trim
    cfg.rightTurnTrimDeg = 0.0f;
    turnController.init(cfg);

    Serial.println("Ready!");
    Serial.println("  Press BTN1 (GPIO13) or send 'l' -> Turn 90 LEFT");
    Serial.println("  Press BTN2 (GPIO4)  or send 'r' -> Turn 90 RIGHT");
}

void loop() {
    static uint32_t lastTickMicros = micros();

    // 1 kHz (1000 Hz) High-Precision Fixed-Timestep Loop
    if (micros() - lastTickMicros >= 1000) {
        lastTickMicros += 1000;

        if (turnController.isActive()) {
            bool inProgress = turnController.update();
            if (!inProgress) {
                stopMotors();
                Serial.println("\n>>> [TURN COMPLETED] Finished 90° Arc! Motors stopped.");
            }
        }
    }

    // Trigger Turn via Pushbuttons
    if (!turnController.isActive()) {
        if (digitalRead(PIN_BTN1) == LOW) {
            delay(50); // Debounce
            if (digitalRead(PIN_BTN1) == LOW) {
                while (digitalRead(PIN_BTN1) == LOW) delay(10);
                delay(200);
                Serial.println("\n>>> Initiating Smooth LEFT Turn (CCW) @ 400 mm/s...");
                turnController.startTurn(TURN_DIR_LEFT);
            }
        } else if (digitalRead(PIN_BTN2) == LOW) {
            delay(50); // Debounce
            if (digitalRead(PIN_BTN2) == LOW) {
                while (digitalRead(PIN_BTN2) == LOW) delay(10);
                delay(200);
                Serial.println("\n>>> Initiating Smooth RIGHT Turn (CW) @ 400 mm/s...");
                turnController.startTurn(TURN_DIR_RIGHT);
            }
        }
    }

    // Trigger Turn via Serial Terminal
    if (Serial.available()) {
        char c = (char)Serial.read();
        if (c == 'l' || c == 'L') {
            Serial.println("\n[Serial] Starting Smooth LEFT Turn...");
            turnController.startTurn(TURN_DIR_LEFT);
        } else if (c == 'r' || c == 'R') {
            Serial.println("\n[Serial] Starting Smooth RIGHT Turn...");
            turnController.startTurn(TURN_DIR_RIGHT);
        } else if (c == 's' || c == 'S') {
            Serial.println("\n[Serial] Emergency STOP!");
            turnController.abort();
            stopMotors();
        }
    }
}
