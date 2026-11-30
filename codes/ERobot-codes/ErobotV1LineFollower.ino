#include "ErovoutikaERobot.h"

// Create the robot object — motor pins are pre-configured
ErovoutikaERobot ERobot;

// Button to trigger calibration
#define BUTTON_PIN 2

// Base speed for line following (0-255)
int baseSpeed = 150;

void setup() {
    Serial.begin(9600);

    // Configure the button with an internal pull-up resistor
    pinMode(BUTTON_PIN, INPUT_PULLUP);

    // Tell the library we are using a 5-channel line sensor array
    ERobot.EroLine(5);

    // (Optional) Manually set sensor pins if your wiring differs from A0-A4
    // const int myPins[5] = { A0, A1, A2, A3, A4 };
    // ERobot.setLinePins(myPins);

    // (Optional) Change calibration duration — default is 5000 ms
    // ERobot.setCalibrationDuration(8000);

    // LED on pin 13 will light up while calibration is running
    ERobot.setIndicatorLED(13);

    Serial.println(F("Press the button to start calibration..."));

    // Wait for the button press before calibrating
    while (digitalRead(BUTTON_PIN) == HIGH) {
        ERobot.motorStop();  // Keep motors still while waiting
    }

    // Spin in place during calibration so sensors sweep over the line
    ERobot.moveMotor(100, -100);

    // Run calibration — the robot should be over the line area
    ERobot.calibrate();

    // Stop and give the user a moment before the main loop starts
    ERobot.motorStop();
    delay(1000);
    Serial.println(F("Calibration complete — starting line follower!"));
}

void loop() {
    /*
     * Sensor layout (top view, front of robot):
     *   Index:  0      1      2      3      4
     *           |  far |  mid | cntr |  mid |  far |
     *           | left | left |      | right| right|
     *
     * detectLineBlack(i) returns true when that sensor sees the black line.
     */

    if (ERobot.detectLineBlack(2)) {
        // Center sensor on line → drive straight
        ERobot.motorForward(baseSpeed);
    }
    else if (ERobot.detectLineBlack(1)) {
        // Slight left of center → gentle correction to the left
        ERobot.moveMotor(80, 120);
    }
    else if (ERobot.detectLineBlack(3)) {
        // Slight right of center → gentle correction to the right
        ERobot.moveMotor(120, 80);
    }
    else if (ERobot.detectLineBlack(0)) {
        // Far left sensor → sharp left turn to get back on line
        ERobot.moveMotor(-50, 250);
    }
    else if (ERobot.detectLineBlack(4)) {
        // Far right sensor → sharp right turn to get back on line
        ERobot.moveMotor(250, -50);
    }
}
