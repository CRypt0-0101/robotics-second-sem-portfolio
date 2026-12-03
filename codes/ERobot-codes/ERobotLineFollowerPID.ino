#include "ErovoutikaERobot.h"

ErovoutikaERobot ERobot;

#define BUTTON_PIN 2

// ── PID tuning constants (adjust these!) ────────────────────────
float Kp = 45.0;   // Proportional gain — reacts to current error
float Ki = 0.0;    // Integral gain — corrects accumulated drift
float Kd = 100;   // Derivative gain — dampens oscillation

// ── Speed settings ──────────────────────────────────────────────
int baseSpeed = 230;
int maxSpeed  = 255;

// ── PID state variables ─────────────────────────────────────────
float lastError = 0;
float integral  = 0;

// Sensor weights: positions from -3 (far left) to +3 (far right)
// Centre sensor has weight 0, so a perfectly centred line gives error = 0
const int weight[5] = { -3, -1, 0, 1, 3 };

void setup() {
    Serial.begin(9600);
    pinMode(BUTTON_PIN, INPUT_PULLUP);

    ERobot.EroLine(5);
    ERobot.setIndicatorLED(13);

    Serial.println(F("=== ERobot PID Line Follower ==="));
    Serial.println(F("Press button to calibrate..."));

    while (digitalRead(BUTTON_PIN) == HIGH) ERobot.motorStop();

    ERobot.moveMotor(100, -100);  // Spin during calibration
    ERobot.calibrate();
    while (digitalRead(BUTTON_PIN) == HIGH) ERobot.motorStop();
}

void loop() {
    // ── Compute weighted position error ───────────────────────────
    int activeSensors = 0;
    float position = 0;

    for (int i = 0; i < 5; i++) {
        if (ERobot.detectLineBlack(i)) {
            position += weight[i];
            activeSensors++;
        }
    }

    // If no sensor detects the line, use the last known error direction
    float error;
    if (activeSensors > 0) {
        error = position / activeSensors;  // Normalised error (-2 to +2)
    } else {
        error = (lastError > 0) ? 5 : -5;  // Exaggerate to recover
    }

    // ── PID calculation ───────────────────────────────────────────
    integral   += error;
    float deriv = error - lastError;
    float correction = (Kp * error) + (Ki * integral) + (Kd * deriv);
    lastError  = error;

    // ── Apply correction to motor speeds ──────────────────────────
    int leftSpeed  = baseSpeed + (int)correction;
    int rightSpeed = baseSpeed - (int)correction;

    leftSpeed  = constrain(leftSpeed,  -maxSpeed, maxSpeed);
    rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);

    ERobot.moveMotor(leftSpeed, rightSpeed);
}
