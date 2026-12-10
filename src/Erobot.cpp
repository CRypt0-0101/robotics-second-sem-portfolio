#include "ErovoutikaERobot.h"

// ══════════════════════════════════════════════════════════════════
//  Constructor
// ══════════════════════════════════════════════════════════════════

ErovoutikaERobot::ErovoutikaERobot() {
  // Default motor pins — ERovoutika standard wiring (TB6612FNG driver)
  _pwmA = 3;
  _ain1 = 4;
  _ain2 = 5;
  _pwmB = 6;
  _bin1 = 7;
  _bin2 = 8;

  // Sensor defaults
  _numSensors  = 5;
  _calDuration = 5000;
  _ledPin      = -1;

  for (int i = 0; i < 8; i++) {
    _sensorPins[i] = A0 + i;
    _sensorMin[i]  = 1023;
    _sensorMax[i]  = 0;
    _threshold[i]  = 500;
  }

  // Configure motor pins as outputs on construction
  _initMotorPins();
}

// ══════════════════════════════════════════════════════════════════
//  Motor Internals
// ══════════════════════════════════════════════════════════════════

void ErovoutikaERobot::_initMotorPins() {
  pinMode(_pwmA, OUTPUT);
  pinMode(_ain1, OUTPUT);
  pinMode(_ain2, OUTPUT);
  pinMode(_pwmB, OUTPUT);
  pinMode(_bin1, OUTPUT);
  pinMode(_bin2, OUTPUT);
}

void ErovoutikaERobot::_driveMotor(int leftSpeed, int rightSpeed) {
  leftSpeed  = constrain(leftSpeed,  -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // Left motor (Motor A)
  analogWrite(_pwmA, abs(leftSpeed));
  digitalWrite(_ain1, leftSpeed >= 0 ? HIGH : LOW);
  digitalWrite(_ain2, leftSpeed <  0 ? HIGH : LOW);

  // Right motor (Motor B)
  analogWrite(_pwmB, abs(rightSpeed));
  digitalWrite(_bin1, rightSpeed >= 0 ? HIGH : LOW);
  digitalWrite(_bin2, rightSpeed <  0 ? HIGH : LOW);
}

// ══════════════════════════════════════════════════════════════════
//  Public Motor Functions
// ══════════════════════════════════════════════════════════════════

void ErovoutikaERobot::setMotorPins(int pwmA, int ain1, int ain2,
                                     int pwmB, int bin1, int bin2) {
  _pwmA = pwmA;  _ain1 = ain1;  _ain2 = ain2;
  _pwmB = pwmB;  _bin1 = bin1;  _bin2 = bin2;
  _initMotorPins();
}

void ErovoutikaERobot::motorForward(int speed) {
  _driveMotor(abs(speed), abs(speed));
}

void ErovoutikaERobot::motorBackward(int speed) {
  _driveMotor(-abs(speed), -abs(speed));
}

void ErovoutikaERobot::motorLeft(int speed) {
  // Pivot turn: left motor reverses, right motor goes forward
  _driveMotor(-abs(speed), abs(speed));
}

void ErovoutikaERobot::motorRight(int speed) {
  // Pivot turn: left motor goes forward, right motor reverses
  _driveMotor(abs(speed), -abs(speed));
}

void ErovoutikaERobot::softTurnLeft(int speed) {
  // Gentle arc: left motor at 30 % speed, right motor at full speed
  int s = abs(speed);
  _driveMotor((int)(s * 0.3), s);
}

void ErovoutikaERobot::softTurnRight(int speed) {
  // Gentle arc: left motor at full speed, right motor at 30 % speed
  int s = abs(speed);
  _driveMotor(s, (int)(s * 0.3));
}

void ErovoutikaERobot::motorStop() {
  _driveMotor(0, 0);
}

void ErovoutikaERobot::moveMotor(int leftSpeed, int rightSpeed) {
  _driveMotor(leftSpeed, rightSpeed);
}

// ══════════════════════════════════════════════════════════════════
//  Line Sensor Configuration
// ══════════════════════════════════════════════════════════════════

void ErovoutikaERobot::EroLine(int channels) {
  _numSensors = constrain(channels, 1, 8);

  // Apply default analog pin mapping: A0, A1, A2 …
  for (int i = 0; i < _numSensors; i++) {
    _sensorPins[i] = A0 + i;
    _sensorMin[i]  = 1023;
    _sensorMax[i]  = 0;
    _threshold[i]  = 500;
  }
}

void ErovoutikaERobot::setLinePins(const int pins[]) {
  for (int i = 0; i < _numSensors; i++) {
    _sensorPins[i] = pins[i];
    pinMode(_sensorPins[i], INPUT);
  }
}

void ErovoutikaERobot::setCalibrationDuration(unsigned long ms) {
  _calDuration = ms;
}

void ErovoutikaERobot::setIndicatorLED(int pin) {
  _ledPin = pin;
  pinMode(_ledPin, OUTPUT);
}

// ══════════════════════════════════════════════════════════════════
//  Calibration
// ══════════════════════════════════════════════════════════════════

void ErovoutikaERobot::calibrate() {
  // Reset min/max for a fresh calibration
  for (int i = 0; i < _numSensors; i++) {
    _sensorMin[i] = 1023;
    _sensorMax[i] = 0;
  }

  // Light up the indicator LED so the user knows calibration is active
  if (_ledPin >= 0) digitalWrite(_ledPin, HIGH);

  Serial.println(F("=== CALIBRATION START ==="));
  Serial.println(F("Sweep sensors over BLACK and WHITE surfaces..."));

  unsigned long startTime = millis();

  while (millis() - startTime < _calDuration) {
    for (int i = 0; i < _numSensors; i++) {
      int val = analogRead(_sensorPins[i]);
      if (val < _sensorMin[i]) _sensorMin[i] = val;
      if (val > _sensorMax[i]) _sensorMax[i] = val;
    }
    delay(10);
  }

  // Compute per-sensor threshold as the midpoint between min and max
  for (int i = 0; i < _numSensors; i++) {
    _threshold[i] = (_sensorMin[i] + _sensorMax[i]) / 2;
  }

  // Turn off the indicator LED
  if (_ledPin >= 0) digitalWrite(_ledPin, LOW);

  printCalibration();
  Serial.println(F("=== CALIBRATION DONE ==="));
}

// ══════════════════════════════════════════════════════════════════
//  Line Detection
// ══════════════════════════════════════════════════════════════════

bool ErovoutikaERobot::detectLineBlack(int sensorIndex) {
  if (sensorIndex < 0 || sensorIndex >= _numSensors) return false;
  // On most IR sensor modules a dark surface gives a HIGHER analog reading
  return analogRead(_sensorPins[sensorIndex]) > _threshold[sensorIndex];
}

bool ErovoutikaERobot::detectLineWhite(int sensorIndex) {
  if (sensorIndex < 0 || sensorIndex >= _numSensors) return false;
  // A white/reflective surface gives a LOWER analog reading
  return analogRead(_sensorPins[sensorIndex]) <= _threshold[sensorIndex];
}

// ══════════════════════════════════════════════════════════════════
//  Sensor Data Access
// ══════════════════════════════════════════════════════════════════

void ErovoutikaERobot::readSensors(int values[]) {
  for (int i = 0; i < _numSensors; i++) {
    values[i] = analogRead(_sensorPins[i]);
  }
}

int ErovoutikaERobot::getThreshold(int sensorIndex) {
  if (sensorIndex < 0 || sensorIndex >= _numSensors) return 0;
  return _threshold[sensorIndex];
}

int ErovoutikaERobot::getMin(int sensorIndex) {
  if (sensorIndex < 0 || sensorIndex >= _numSensors) return 0;
  return _sensorMin[sensorIndex];
}

int ErovoutikaERobot::getMax(int sensorIndex) {
  if (sensorIndex < 0 || sensorIndex >= _numSensors) return 0;
  return _sensorMax[sensorIndex];
}

int ErovoutikaERobot::getNumSensors() {
  return _numSensors;
}

void ErovoutikaERobot::printCalibration() {
  Serial.println(F("Sensor\tMin\tMax\tThreshold"));
  for (int i = 0; i < _numSensors; i++) {
    Serial.print(i);
    Serial.print('\t');
    Serial.print(_sensorMin[i]);
    Serial.print('\t');
    Serial.print(_sensorMax[i]);
    Serial.print('\t');
    Serial.println(_threshold[i]);
  }
}#include "ErovoutikaERobot.h"

// ══════════════════════════════════════════════════════════════════
//  Constructor
// ══════════════════════════════════════════════════════════════════

ErovoutikaERobot::ErovoutikaERobot() {
  // Default motor pins — ERovoutika standard wiring (TB6612FNG driver)
  _pwmA = 3;
  _ain1 = 4;
  _ain2 = 5;
  _pwmB = 6;
  _bin1 = 7;
  _bin2 = 8;

  // Sensor defaults
  _numSensors  = 5;
  _calDuration = 5000;
  _ledPin      = -1;

  for (int i = 0; i < 8; i++) {
    _sensorPins[i] = A0 + i;
    _sensorMin[i]  = 1023;
    _sensorMax[i]  = 0;
    _threshold[i]  = 500;
  }

  // Configure motor pins as outputs on construction
  _initMotorPins();
}

// ══════════════════════════════════════════════════════════════════
//  Motor Internals
// ══════════════════════════════════════════════════════════════════

void ErovoutikaERobot::_initMotorPins() {
  pinMode(_pwmA, OUTPUT);
  pinMode(_ain1, OUTPUT);
  pinMode(_ain2, OUTPUT);
  pinMode(_pwmB, OUTPUT);
  pinMode(_bin1, OUTPUT);
  pinMode(_bin2, OUTPUT);
}

void ErovoutikaERobot::_driveMotor(int leftSpeed, int rightSpeed) {
  leftSpeed  = constrain(leftSpeed,  -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // Left motor (Motor A)
  analogWrite(_pwmA, abs(leftSpeed));
  digitalWrite(_ain1, leftSpeed >= 0 ? HIGH : LOW);
  digitalWrite(_ain2, leftSpeed <  0 ? HIGH : LOW);

  // Right motor (Motor B)
  analogWrite(_pwmB, abs(rightSpeed));
  digitalWrite(_bin1, rightSpeed >= 0 ? HIGH : LOW);
  digitalWrite(_bin2, rightSpeed <  0 ? HIGH : LOW);
}

// ══════════════════════════════════════════════════════════════════
//  Public Motor Functions
// ══════════════════════════════════════════════════════════════════

void ErovoutikaERobot::setMotorPins(int pwmA, int ain1, int ain2,
                                     int pwmB, int bin1, int bin2) {
  _pwmA = pwmA;  _ain1 = ain1;  _ain2 = ain2;
  _pwmB = pwmB;  _bin1 = bin1;  _bin2 = bin2;
  _initMotorPins();
}

void ErovoutikaERobot::motorForward(int speed) {
  _driveMotor(abs(speed), abs(speed));
}

void ErovoutikaERobot::motorBackward(int speed) {
  _driveMotor(-abs(speed), -abs(speed));
}

void ErovoutikaERobot::motorLeft(int speed) {
  // Pivot turn: left motor reverses, right motor goes forward
  _driveMotor(-abs(speed), abs(speed));
}

void ErovoutikaERobot::motorRight(int speed) {
  // Pivot turn: left motor goes forward, right motor reverses
  _driveMotor(abs(speed), -abs(speed));
}

void ErovoutikaERobot::softTurnLeft(int speed) {
  // Gentle arc: left motor at 30 % speed, right motor at full speed
  int s = abs(speed);
  _driveMotor((int)(s * 0.3), s);
}

void ErovoutikaERobot::softTurnRight(int speed) {
  // Gentle arc: left motor at full speed, right motor at 30 % speed
  int s = abs(speed);
  _driveMotor(s, (int)(s * 0.3));
}

void ErovoutikaERobot::motorStop() {
  _driveMotor(0, 0);
}

void ErovoutikaERobot::moveMotor(int leftSpeed, int rightSpeed) {
  _driveMotor(leftSpeed, rightSpeed);
}

// ══════════════════════════════════════════════════════════════════
//  Line Sensor Configuration
// ══════════════════════════════════════════════════════════════════

void ErovoutikaERobot::EroLine(int channels) {
  _numSensors = constrain(channels, 1, 8);

  // Apply default analog pin mapping: A0, A1, A2 …
  for (int i = 0; i < _numSensors; i++) {
    _sensorPins[i] = A0 + i;
    _sensorMin[i]  = 1023;
    _sensorMax[i]  = 0;
    _threshold[i]  = 500;
  }
}

void ErovoutikaERobot::setLinePins(const int pins[]) {
  for (int i = 0; i < _numSensors; i++) {
    _sensorPins[i] = pins[i];
    pinMode(_sensorPins[i], INPUT);
  }
}

void ErovoutikaERobot::setCalibrationDuration(unsigned long ms) {
  _calDuration = ms;
}

void ErovoutikaERobot::setIndicatorLED(int pin) {
  _ledPin = pin;
  pinMode(_ledPin, OUTPUT);
}

// ══════════════════════════════════════════════════════════════════
//  Calibration
// ══════════════════════════════════════════════════════════════════

void ErovoutikaERobot::calibrate() {
  // Reset min/max for a fresh calibration
  for (int i = 0; i < _numSensors; i++) {
    _sensorMin[i] = 1023;
    _sensorMax[i] = 0;
  }

  // Light up the indicator LED so the user knows calibration is active
  if (_ledPin >= 0) digitalWrite(_ledPin, HIGH);

  Serial.println(F("=== CALIBRATION START ==="));
  Serial.println(F("Sweep sensors over BLACK and WHITE surfaces..."));

  unsigned long startTime = millis();

  while (millis() - startTime < _calDuration) {
    for (int i = 0; i < _numSensors; i++) {
      int val = analogRead(_sensorPins[i]);
      if (val < _sensorMin[i]) _sensorMin[i] = val;
      if (val > _sensorMax[i]) _sensorMax[i] = val;
    }
    delay(10);
  }

  // Compute per-sensor threshold as the midpoint between min and max
  for (int i = 0; i < _numSensors; i++) {
    _threshold[i] = (_sensorMin[i] + _sensorMax[i]) / 2;
  }

  // Turn off the indicator LED
  if (_ledPin >= 0) digitalWrite(_ledPin, LOW);

  printCalibration();
  Serial.println(F("=== CALIBRATION DONE ==="));
}

// ══════════════════════════════════════════════════════════════════
//  Line Detection
// ══════════════════════════════════════════════════════════════════

bool ErovoutikaERobot::detectLineBlack(int sensorIndex) {
  if (sensorIndex < 0 || sensorIndex >= _numSensors) return false;
  // On most IR sensor modules a dark surface gives a HIGHER analog reading
  return analogRead(_sensorPins[sensorIndex]) > _threshold[sensorIndex];
}

bool ErovoutikaERobot::detectLineWhite(int sensorIndex) {
  if (sensorIndex < 0 || sensorIndex >= _numSensors) return false;
  // A white/reflective surface gives a LOWER analog reading
  return analogRead(_sensorPins[sensorIndex]) <= _threshold[sensorIndex];
}

// ══════════════════════════════════════════════════════════════════
//  Sensor Data Access
// ══════════════════════════════════════════════════════════════════

void ErovoutikaERobot::readSensors(int values[]) {
  for (int i = 0; i < _numSensors; i++) {
    values[i] = analogRead(_sensorPins[i]);
  }
}

int ErovoutikaERobot::getThreshold(int sensorIndex) {
  if (sensorIndex < 0 || sensorIndex >= _numSensors) return 0;
  return _threshold[sensorIndex];
}

int ErovoutikaERobot::getMin(int sensorIndex) {
  if (sensorIndex < 0 || sensorIndex >= _numSensors) return 0;
  return _sensorMin[sensorIndex];
}

int ErovoutikaERobot::getMax(int sensorIndex) {
  if (sensorIndex < 0 || sensorIndex >= _numSensors) return 0;
  return _sensorMax[sensorIndex];
}

int ErovoutikaERobot::getNumSensors() {
  return _numSensors;
}

void ErovoutikaERobot::printCalibration() {
  Serial.println(F("Sensor\tMin\tMax\tThreshold"));
  for (int i = 0; i < _numSensors; i++) {
    Serial.print(i);
    Serial.print('\t');
    Serial.print(_sensorMin[i]);
    Serial.print('\t');
    Serial.print(_sensorMax[i]);
    Serial.print('\t');
    Serial.println(_threshold[i]);
  }
}
