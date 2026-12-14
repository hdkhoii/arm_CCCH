#include "stepper_driver.h"
#include "config.h"
#include "pinout_wemosD1R32.h"

StepperAxis::StepperAxis(uint8_t stepPin, uint8_t dirPin, bool invertDir)
  : _stepPin(stepPin),
    _dirPin(dirPin),
    _invertDir(invertDir),
    _lastDir(0),
    _currentSteps(0),
    _targetSteps(0) {}

void StepperAxis::begin() {
  pinMode(_stepPin, OUTPUT);
  pinMode(_dirPin, OUTPUT);
  digitalWrite(_stepPin, LOW);
  digitalWrite(_dirPin, LOW);
  _lastDir = 0;
}

void StepperAxis::applyDirection(int8_t dir) {
  if (dir == 0 || dir == _lastDir) return;
  bool pinHigh = (dir > 0);
  if (_invertDir) pinHigh = !pinHigh;
  digitalWrite(_dirPin, pinHigh ? HIGH : LOW);
  _lastDir = dir;
  // A4988 requires >= 200ns DIR setup time before STEP rising edge
  delayMicroseconds(1);
}

void StepperAxis::stepOnce(int8_t dir) {
  if (dir == 0) return;
  applyDirection(dir);
  digitalWrite(_stepPin, HIGH);
  delayMicroseconds(5); // A4988 min pulse width is 1us (5us safer for 3.3V ESP32)
  digitalWrite(_stepPin, LOW);
  _currentSteps += (dir > 0) ? 1 : -1;
}

void StepperAxis::setTargetSteps(int32_t target) {
  _targetSteps = target;
}

void StepperAxis::setCurrentSteps(int32_t steps) {
  _currentSteps = steps;
  _targetSteps = steps;
}

void StepperAxis::stopImmediate() {
  _targetSteps = _currentSteps;
}

bool StepperAxis::updateOneStepTowardTarget() {
  int32_t diff = _targetSteps - _currentSteps;
  if (diff == 0) return false;
  stepOnce(diff > 0 ? 1 : -1);
  return true;
}

StepperManager::StepperManager()
  : axisX(X_STEP_PIN, X_DIR_PIN, X_INVERT_DIR),
    axisY(Y_STEP_PIN, Y_DIR_PIN, Y_INVERT_DIR),
    axisZ(Z_STEP_PIN, Z_DIR_PIN, Z_INVERT_DIR),
    _enabled(false) {}

void StepperManager::begin() {
  pinMode(STEPPERS_ENABLE_PIN, OUTPUT);
  disable();
  axisX.begin();
  axisY.begin();
  axisZ.begin();
}

void StepperManager::enable() {
  digitalWrite(STEPPERS_ENABLE_PIN, LOW); // Active LOW on CNC Shield v3 / A4988
  _enabled = true;
}

void StepperManager::disable() {
  digitalWrite(STEPPERS_ENABLE_PIN, HIGH);
  _enabled = false;
}

void StepperManager::stopAllImmediate() {
  axisX.stopImmediate();
  axisY.stopImmediate();
  axisZ.stopImmediate();
}
