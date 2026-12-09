#ifndef EROVOUTIKA_EROBOT_H
#define EROVOUTIKA_EROBOT_H

#include <Arduino.h>

class ErovoutikaERobot {
public:
    // ── Constructor ─────────────────────────────────────────────────
    ErovoutikaERobot();

    // ══════════════════════════════════════════════════════════════════
    //  MOTOR CONTROL
    // ══════════════════════════════════════════════════════════════════

    /**
     * Move the robot forward at the given speed (0-255).
     */
    void motorForward(int speed);

    /**
     * Move the robot backward at the given speed (0-255).
     */
    void motorBackward(int speed);

    /**
     * Pivot-turn (spin) to the left at the given speed.
     * Left motor reverses, right motor goes forward.
     */
    void motorLeft(int speed);

    /**
     * Pivot-turn (spin) to the right at the given speed.
     * Left motor goes forward, right motor reverses.
     */
    void motorRight(int speed);

    /**
     * Gentle arc-turn to the left.
     * Left motor runs slower while right motor runs at full given speed.
     */
    void softTurnLeft(int speed);

    /**
     * Gentle arc-turn to the right.
     * Right motor runs slower while left motor runs at full given speed.
     */
    void softTurnRight(int speed);

    /**
     * Stop both motors immediately.
     */
    void motorStop();

    /**
     * Full manual motor control — set individual speed and direction
     * for each motor. Positive = forward, negative = reverse.
     * Range: -255 to 255.
     */
    void moveMotor(int leftSpeed, int rightSpeed);

    /**
     * Override the default motor pins if your wiring differs.
     * Order: PWMA, AIN1, AIN2, PWMB, BIN1, BIN2
     */
    void setMotorPins(int pwmA, int ain1, int ain2, int pwmB, int bin1, int bin2);

    // ══════════════════════════════════════════════════════════════════
    //  LINE SENSOR CONFIGURATION & CALIBRATION
    // ══════════════════════════════════════════════════════════════════

    /**
     * Select the number of line-sensor channels (5 or 8) and apply
     * default pin mapping.
     *   EroLine(5) → uses A0-A4
     *   EroLine(8) → uses A0-A7
     */
    void EroLine(int channels);

    /**
     * Manually set which analog pins the line sensors use.
     * The array must have at least as many elements as the channel count
     * selected with EroLine().
     */
    void setLinePins(const int pins[]);

    /**
     * Set how long the calibration sweep lasts (milliseconds).
     * Default: 5000 ms.
     */
    void setCalibrationDuration(unsigned long ms);

    /**
     * Assign an LED pin that lights up while calibration is running.
     */
    void setIndicatorLED(int pin);

    /**
     * Run the calibration routine — slowly sweep the sensors over
     * BLACK and WHITE surfaces so the library can learn the min/max
     * readings and compute per-sensor thresholds.
     */
    void calibrate();

    // ── Line Detection ──────────────────────────────────────────────

    /**
     * Returns true if the given sensor detects a BLACK line.
     * (sensor reading is ABOVE the threshold — dark surface reflects
     * less IR, producing a higher analog value on most modules)
     */
    bool detectLineBlack(int sensorIndex);

    /**
     * Returns true if the given sensor detects a WHITE line.
     * (sensor reading is BELOW the threshold)
     */
    bool detectLineWhite(int sensorIndex);

    // ── Sensor Data Access ──────────────────────────────────────────

    /** Read all sensor channels into the caller's array (raw ADC values). */
    void readSensors(int values[]);

    /** Get the auto-computed threshold for a specific sensor. */
    int getThreshold(int sensorIndex);

    /** Get the minimum value recorded during calibration. */
    int getMin(int sensorIndex);

    /** Get the maximum value recorded during calibration. */
    int getMax(int sensorIndex);

    /** Get the number of active line-sensor channels. */
    int getNumSensors();

    /** Print a neat calibration summary to the Serial monitor. */
    void printCalibration();

private:
    // Motor pins (defaults match the ERovoutika standard wiring)
    int _pwmA, _ain1, _ain2;
    int _pwmB, _bin1, _bin2;

    // Sensor state
    int  _numSensors;
    int  _sensorPins[8];
    int  _sensorMin[8];
    int  _sensorMax[8];
    int  _threshold[8];
    unsigned long _calDuration;
    int  _ledPin;

    // Internal helpers
    void _initMotorPins();
    void _driveMotor(int leftSpeed, int rightSpeed);
};

#endif
