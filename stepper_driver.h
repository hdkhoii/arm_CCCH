#pragma once
#include <Arduino.h>

class StepperAxis {
public:
  StepperAxis(uint8_t stepPin, uint8_t dirPin, bool invertDir);

  void begin();
  void setTargetSteps(int32_t target);
  int32_t getCurrentSteps() const { return _currentSteps; }
  int32_t getTargetSteps() const { return _targetSteps; }
  void setCurrentSteps(int32_t steps);
  void stopImmediate();

  // Issue a single step in direction (+1 or -1) immediately (used by homing & scheduler)
  void stepOnce(int8_t dir);

  // Move one step toward _targetSteps if not yet there; returns true if stepped
  bool updateOneStepTowardTarget();

  bool isAtTarget() const { return _currentSteps == _targetSteps; }

private:
  uint8_t _stepPin;
  uint8_t _dirPin;
  bool _invertDir;
  int8_t _lastDir;
  volatile int32_t _currentSteps;
  volatile int32_t _targetSteps;

  void applyDirection(int8_t dir);
};

class StepperManager {
public:
  StepperManager();

  void begin();
  void enable();
  void disable();
  bool isEnabled() const { return _enabled; }
  void stopAllImmediate();

  StepperAxis axisX; // Upper shank (Elbow / J3)
  StepperAxis axisY; // Lower shank (Shoulder / J2)
  StepperAxis axisZ; // Base rotation (Main Body / J1)

private:
  bool _enabled;
};
