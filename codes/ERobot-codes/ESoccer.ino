#include <ErovoutikaERobot.h>

// Create the robot object — motor pins are pre-configured
ErovoutikaERobot ERobot;

// Current speed value — mapped from speed level (0-10)
int spd;

// Speed level received from the app (0-9, plus q=10)
int speedLevel = 4;

void setup() {
    // Start serial communication at 9600 baud (HC-05 default)
    Serial.begin(9600);
    Serial.println(F("=== ERobot Soccer Mode ==="));
    Serial.println(F("Waiting for Bluetooth commands..."));
}

void loop() {
    // Check if there is incoming Bluetooth data
    if (Serial.available()) {
        char cmd = Serial.read();

        switch (cmd) {
            // ── Direction commands ──────────────────────────────────────
            case 'S': ERobot.motorStop();                         break;  // Stop
            case 'F': ERobot.motorForward(spd);                   break;  // Forward
            case 'B': ERobot.motorBackward(spd);                  break;  // Backward
            case 'L': ERobot.moveMotor(-spd * 0.5, spd);         break;  // Turn left
            case 'R': ERobot.moveMotor(spd, -spd * 0.5);         break;  // Turn right
            case 'G': ERobot.moveMotor(spd * 0.5, spd);          break;  // Forward-left (diagonal)
            case 'H': ERobot.moveMotor(spd, spd * 0.5);          break;  // Forward-right (diagonal)
            case 'I': ERobot.moveMotor(-spd * 0.5, -spd);        break;  // Backward-left (diagonal)
            case 'J': ERobot.moveMotor(-spd, -spd * 0.5);        break;  // Backward-right (diagonal)

            // ── Speed level commands (0-9 and q for max) ───────────────
            case '0': speedLevel = 0;  break;
            case '1': speedLevel = 1;  break;
            case '2': speedLevel = 2;  break;
            case '3': speedLevel = 3;  break;
            case '4': speedLevel = 4;  break;
            case '5': speedLevel = 5;  break;
            case '6': speedLevel = 6;  break;
            case '7': speedLevel = 7;  break;
            case '8': speedLevel = 8;  break;
            case '9': speedLevel = 9;  break;
            case 'q': speedLevel = 10; break;  // Maximum speed
        }
    }

    // Map speed level (0-9) to PWM range (50-255)
    spd = map(speedLevel, 0, 9, 50, 255);
}
