#pragma once
#include <Arduino.h>
#include "config.h"
#include "pinout_wemosD1R32.h"

// ============================================================================
//  NATIVE ESP32 SERVO GRIPPER DRIVER (Zero External Library - LEDC 50Hz PWM)
//  - Compatible with both ESP32 Arduino Core 2.x and 3.x
//  - Non-blocking smooth angular ramping (gentle grip for egg & sphere!)
//  - Live calibration of Open/Close angles persisted in NVS Flash
// ============================================================================

class GripperServo {
public:
  GripperServo();

  void begin();
  void update(); // Call in loop() for smooth non-blocking servo ramping
  bool setWristAngle(int deg);
  int getWristAngle() const { return _wristDeg; } // -1 if PWM unavailable

  // Command target angle (0..180 deg) with optional ramp speed (deg/s, 0 = instant)
  void setAngle(float deg, float rampDps = GRIPPER_DEFAULT_RAMP_DPS);
  void open(float rampDps = GRIPPER_DEFAULT_RAMP_DPS);
  void close(float rampDps = GRIPPER_DEFAULT_RAMP_DPS);
  void closeTo(float deg, float rampDps = GRIPPER_DEFAULT_RAMP_DPS);

  // Calibration getters/setters
  void setOpenAngle(float deg);
  void setCloseAngle(float deg);
  float getOpenAngle() const { return _openDeg; }
  float getCloseAngle() const { return _closeDeg; }

  // Status
  float getCurrentAngle() const { return _currentDeg; }
  float getTargetAngle() const { return _targetDeg; }
  bool isMoving() const { return fabsf(_currentDeg - _targetDeg) > 0.25f; }
  bool isClosed() const { return fabsf(_targetDeg - _closeDeg) < fabsf(_targetDeg - _openDeg); }

  // NVS Flash persistence
  bool saveCalibration();
  bool loadCalibration();

private:
  int _wristDeg = -1;
  float _currentDeg;
  float _targetDeg;
  float _rampDps;
  float _openDeg;
  float _closeDeg;
  uint32_t _lastUpdateUs;
  bool _initialized;

  void writeHardwareAngle(float deg);
};
