#include "ErovoutikaERobot.h"

// Create the robot object — motor pins are pre-configured
ErovoutikaERobot ERobot;

// Button to trigger calibration
#define BUTTON_PIN 2

// Base and maximum speeds (0-255)
int baseSpeed = 160;
int maxSpeed  = 250;

void setup() {
    Serial.begin(9600);

    // Configure the button with an internal pull-up resistor
    pinMode(BUTTON_PIN, INPUT_PULLUP);

    // Tell the library we are using an 8-channel line sensor array
    ERobot.EroLine(8);

    // (Optional) Override default pin mapping if your wiring is different
    // const int myPins[8] = { A0, A1, A2, A3, A4, A5, A6, A7 };
    // ERobot.setLinePins(myPins);

    // LED on pin 13 will light up while calibration is running
    ERobot.setIndicatorLED(13);

    Serial.println(F("Press the button to start calibration..."));

    // Wait for button press
    while (digitalRead(BUTTON_PIN) == HIGH) {
        ERobot.motorStop();
    }

    // Spin slowly during calibration so the sensors sweep across the line
    ERobot.moveMotor(150, -150);

    // Run calibration
    ERobot.calibrate();

    // Stop and prepare for line following
    ERobot.motorStop();
    delay(1000);
    Serial.println(F("Calibration complete — starting 8-channel line follower!"));
}

void loop() {
    /*
     * Sensor layout (top view, front of robot) — 8 channels:
     *   Index:  0    1    2    3    4    5    6    7
     *           far  mid  inr  cnL  cnR  inr  mid  far
     *           L    L    L         R    R    R
     *
     * With 8 sensors the two center positions are indices 3 and 4.
     * detectLineBlack(i) returns true when a sensor sees the black line.
     */

    // ── Center sensors — go straight ──────────────────────────────
    if (ERobot.detectLineBlack(3) || ERobot.detectLineBlack(4)) {
        ERobot.motorForward(baseSpeed);
    }
    // ── Inner sensors — small correction ──────────────────────────
    else if (ERobot.detectLineBlack(2)) {
        // Line drifting left → gentle left correction
        ERobot.moveMotor(baseSpeed * 0.5, baseSpeed);
    }
    else if (ERobot.detectLineBlack(5)) {
        // Line drifting right → gentle right correction
        ERobot.moveMotor(baseSpeed, baseSpeed * 0.5);
    }
    // ── Middle sensors — medium correction ────────────────────────
    else if (ERobot.detectLineBlack(1)) {
        ERobot.moveMotor(0, maxSpeed);
    }
    else if (ERobot.detectLineBlack(6)) {
        ERobot.moveMotor(maxSpeed, 0);
    }
    // ── Outer sensors — sharp correction ──────────────────────────
    else if (ERobot.detectLineBlack(0)) {
        // Line far left → hard left turn
        ERobot.moveMotor(-100, maxSpeed);
    }
    else if (ERobot.detectLineBlack(7)) {
        // Line far right → hard right turn
        ERobot.moveMotor(maxSpeed, -100);
    }
}
