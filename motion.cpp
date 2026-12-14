#include "motion.h"
#include "pinout_wemosD1R32.h"
#include <math.h>

MotionController::MotionController(StepperManager& steppers, EndstopManager& endstops)
  : _steppers(steppers),
    _endstops(endstops),
    _qHead(0),
    _qTail(0),
    _qCount(0),
    _hasActive(false),
    _segDurationUs(0.0f),
    _segElapsedUs(0.0f),
    _lastUpdateUs(0),
    _lastInterpUs(0),
    _dwellStartMs(0),
    _profile(SpeedProfile::SCURVE_QUINTIC),
    _speedOverridePct(100),
    _paused(false),
    _relativeMode(false),
    _workOffset({0.0f, 0.0f, 0.0f}),
    _gripperHookCb(nullptr),
    _gripperActionCb(nullptr),
    _homingState(HomingState::NONE),
    _isHomed(false),
    _homingLastStepUs(0),
    _homingStepCounter(0) {
  _plannedCart = Kinematics::getHomeCartesian();
  _plannedJoints = Kinematics::getHomeJoints();
}

void MotionController::begin() {
  _steppers.axisX.setCurrentSteps(0);
  _steppers.axisY.setCurrentSteps(0);
  _steppers.axisZ.setCurrentSteps(0);
  syncPlannerToCurrentSteps();
  _lastUpdateUs = micros();
  _lastInterpUs = _lastUpdateUs;
}

void MotionController::syncPlannerToCurrentSteps() {
  _plannedJoints = getCurrentJoints();
  _plannedCart = Kinematics::forward(_plannedJoints);
}

StepPos MotionController::getCurrentSteps() const {
  return {
    _steppers.axisX.getCurrentSteps(),
    _steppers.axisY.getCurrentSteps(),
    _steppers.axisZ.getCurrentSteps()
  };
}

JointAngles MotionController::getCurrentJoints() const {
  return Kinematics::stepsToJoints(getCurrentSteps());
}

CartesianPos MotionController::getCurrentMachineCartesian() const {
  return Kinematics::forward(getCurrentJoints());
}

CartesianPos MotionController::getCurrentWorkCartesian() const {
  CartesianPos m = getCurrentMachineCartesian();
  return { m.x - _workOffset.x, m.y - _workOffset.y, m.z - _workOffset.z };
}

void MotionController::setSpeedOverride(uint16_t percent) {
  if (percent < 10) percent = 10;
  if (percent > 200) percent = 200;
  _speedOverridePct = percent;
}

bool MotionController::isQueueFull() const {
  return _qCount >= MOTION_QUEUE_SIZE;
}

bool MotionController::isBusy() const {
  return isHoming() || _teleopActive || _hasActive || _qCount > 0 ||
         !_steppers.axisX.isAtTarget() ||
         !_steppers.axisY.isAtTarget() ||
         !_steppers.axisZ.isAtTarget();
}

bool MotionController::pushQueue(const MotionCmd& cmd) {
  if (isQueueFull()) return false;
  _queue[_qTail] = cmd;
  _qTail = (_qTail + 1) % MOTION_QUEUE_SIZE;
  _qCount++;
  return true;
}

bool MotionController::popQueue(MotionCmd& out) {
  if (_qCount == 0) return false;
  out = _queue[_qHead];
  _qHead = (_qHead + 1) % MOTION_QUEUE_SIZE;
  _qCount--;
  return true;
}

void MotionController::clearQueue() {
  _qHead = 0;
  _qTail = 0;
  _qCount = 0;
  _hasActive = false;
  syncPlannerToCurrentSteps();
}

void MotionController::pause() {
  _paused = true;
}

void MotionController::resume() {
  _paused = false;
  _lastUpdateUs = micros();
  _lastInterpUs = _lastUpdateUs;
}

void MotionController::emergencyStop() {
  cancelHoming();
  _teleopActive = false;
  clearQueue();
  _steppers.stopAllImmediate();
  _paused = false;
  syncPlannerToCurrentSteps();
}

KinError MotionController::enqueueLinear(const CartesianPos& target, float feedrateMms) {
  if (isQueueFull()) return KinError::UNREACHABLE_GEOMETRY;

  JointAngles targetJ;
  KinError err = Kinematics::inverse(target, targetJ);
  if (err != KinError::OK) return err;

  // Validate midpoint along linear segment to catch workspace bow-in/collision early
  CartesianPos mid = {
    0.5f * (_plannedCart.x + target.x),
    0.5f * (_plannedCart.y + target.y),
    0.5f * (_plannedCart.z + target.z)
  };
  JointAngles midJ;
  KinError midErr = Kinematics::inverse(mid, midJ);
  if (midErr != KinError::OK) return midErr;

  if (feedrateMms < MIN_FEEDRATE_MMS) feedrateMms = MIN_FEEDRATE_MMS;
  if (feedrateMms > MAX_FEEDRATE_MMS) feedrateMms = MAX_FEEDRATE_MMS;

  MotionCmd cmd{};
  cmd.type = MotionType::LINEAR_CART;
  cmd.targetCart = target;
  cmd.targetJoints = targetJ;
  cmd.speed = feedrateMms;

  if (!pushQueue(cmd)) return KinError::UNREACHABLE_GEOMETRY;
  _plannedCart = target;
  _plannedJoints = targetJ;
  return KinError::OK;
}

KinError MotionController::enqueueJointPTP(const JointAngles& target, float speedDps) {
  if (isQueueFull()) return KinError::UNREACHABLE_GEOMETRY;

  KinError err = Kinematics::validateJoints(target);
  if (err != KinError::OK) return err;

  CartesianPos targetC = Kinematics::forward(target);
  KinError cartErr = Kinematics::validateCartesian(targetC);
  if (cartErr != KinError::OK) return cartErr;

  if (speedDps < 5.0f) speedDps = 5.0f;
  if (speedDps > MAX_JOINT_SPEED_DPS) speedDps = MAX_JOINT_SPEED_DPS;

  MotionCmd cmd{};
  cmd.type = MotionType::JOINT_PTP;
  cmd.targetJoints = target;
  cmd.targetCart = targetC;
  cmd.speed = speedDps;

  if (!pushQueue(cmd)) return KinError::UNREACHABLE_GEOMETRY;
  _plannedJoints = target;
  _plannedCart = targetC;
  return KinError::OK;
}

KinError MotionController::enqueueArcXY(const CartesianPos& target, float offsetI, float offsetJ, bool clockwise, float feedrateMms) {
  CartesianPos start = _plannedCart;
  float cx = start.x + offsetI;
  float cy = start.y + offsetJ;
  float radius = sqrtf(offsetI * offsetI + offsetJ * offsetJ);
  if (radius < 1.0f) return KinError::UNREACHABLE_GEOMETRY;

  float startAngle = atan2f(start.y - cy, start.x - cx);
  float endAngle   = atan2f(target.y - cy, target.x - cx);
  float sweep = endAngle - startAngle;

  if (clockwise) {
    if (sweep >= 0.0f) sweep -= 2.0f * PI;
  } else {
    if (sweep <= 0.0f) sweep += 2.0f * PI;
  }

  float arcLen = fabsf(sweep) * radius;
  int segments = (int)ceilf(arcLen / ARC_SEGMENT_MM);
  if (segments < 1) segments = 1;
  if (segments > (MOTION_QUEUE_SIZE - _qCount)) {
    segments = MOTION_QUEUE_SIZE - _qCount;
  }
  if (segments <= 0) return KinError::UNREACHABLE_GEOMETRY;

  // Pre-validate all points along the arc before pushing anything
  for (int i = 1; i <= segments; i++) {
    float frac = (float)i / (float)segments;
    float ang = startAngle + sweep * frac;
    CartesianPos p = {
      cx + radius * cosf(ang),
      cy + radius * sinf(ang),
      start.z + (target.z - start.z) * frac
    };
    JointAngles j;
    KinError err = Kinematics::inverse(p, j);
    if (err != KinError::OK) return err;
  }

  // Enqueue validated segments
  for (int i = 1; i <= segments; i++) {
    float frac = (float)i / (float)segments;
    float ang = startAngle + sweep * frac;
    CartesianPos p = {
      cx + radius * cosf(ang),
      cy + radius * sinf(ang),
      start.z + (target.z - start.z) * frac
    };
    KinError err = enqueueLinear(p, feedrateMms);
    if (err != KinError::OK) return err;
  }
  return KinError::OK;
}

bool MotionController::enqueueDwell(uint32_t dwellMs) {
  MotionCmd cmd{};
  cmd.type = MotionType::DWELL;
  cmd.dwellMs = dwellMs;
  return pushQueue(cmd);
}

bool MotionController::enqueueGripperHook(int8_t tag) {
  MotionCmd cmd{};
  cmd.type = MotionType::GRIPPER_HOOK;
  cmd.gripperTag = tag;
  return pushQueue(cmd);
}

bool MotionController::enqueueGripperServo(float angleDeg, float rampDps) {
  MotionCmd cmd{};
  cmd.type = MotionType::GRIPPER_SERVO;
  cmd.gripperAngle = angleDeg;
  cmd.gripperRampDps = rampDps;
  return pushQueue(cmd);
}

float MotionController::evaluateProfile(float tau) const {
  if (tau <= 0.0f) return 0.0f;
  if (tau >= 1.0f) return 1.0f;

  switch (_profile) {
    case SpeedProfile::FLAT:
      return tau;

    case SpeedProfile::TRAPEZOIDAL: {
      const float a = DEFAULT_ACCEL_FRACTION;
      const float vp = 1.0f / (1.0f - a);
      if (tau < a) {
        return (vp / (2.0f * a)) * tau * tau;
      } else if (tau <= (1.0f - a)) {
        return (0.5f * vp * a) + vp * (tau - a);
      } else {
        float u = 1.0f - tau;
        return 1.0f - (vp / (2.0f * a)) * u * u;
      }
    }

    case SpeedProfile::COSINE:
      return 0.5f * (1.0f - cosf(PI * tau));

    case SpeedProfile::SCURVE_QUINTIC:
    default: {
      // Minimum-jerk 5th-order polynomial: s(t) = 10t^3 - 15t^4 + 6t^5
      float t2 = tau * tau;
      float t3 = t2 * tau;
      return t3 * (10.0f + tau * (-15.0f + 6.0f * tau));
    }
  }
}

void MotionController::startNextSegment() {
  if (!popQueue(_activeCmd)) {
    _hasActive = false;
    return;
  }

  _hasActive = true;
  _segElapsedUs = 0.0f;
  _lastUpdateUs = micros();
  _lastInterpUs = _lastUpdateUs;

  if (_activeCmd.type == MotionType::DWELL) {
    _dwellStartMs = millis();
    return;
  }

  if (_activeCmd.type == MotionType::GRIPPER_HOOK) {
    if (_gripperHookCb) {
      _gripperHookCb(_activeCmd.gripperTag);
    }
    _hasActive = false;
    return;
  }

  if (_activeCmd.type == MotionType::GRIPPER_SERVO) {
    if (_gripperActionCb) {
      _gripperActionCb(_activeCmd.gripperAngle, _activeCmd.gripperRampDps);
    }
    _hasActive = false;
    return;
  }

  _segStartJoints = getCurrentJoints();
  _segStartCart = Kinematics::forward(_segStartJoints);

  // He so van toc dinh cua S-Curve bac 5 (1.875x) de khong vuot tran luc keo
  float peakFactor = (_profile == SpeedProfile::SCURVE_QUINTIC) ? 1.875f : 1.0f;

  if (_activeCmd.type == MotionType::LINEAR_CART) {
    float dx = _activeCmd.targetCart.x - _segStartCart.x;
    float dy = _activeCmd.targetCart.y - _segStartCart.y;
    float dz = _activeCmd.targetCart.z - _segStartCart.z;
    float dist = sqrtf(dx * dx + dy * dy + dz * dz);
    float durationSec = (dist > 0.001f) ? (dist / _activeCmd.speed) : 0.0f;
    float dj1 = fabsf(_activeCmd.targetJoints.j1 - _segStartJoints.j1);
    float dj2 = fabsf(_activeCmd.targetJoints.j2 - _segStartJoints.j2);
    float dj3 = fabsf(_activeCmd.targetJoints.j3 - _segStartJoints.j3);
    float maxDj = max(dj1, max(dj2, dj3));
    float minJointSec = (maxDj * peakFactor) / MAX_JOINT_SPEED_DPS;
    if (durationSec < minJointSec) durationSec = minJointSec;
    _segDurationUs = durationSec * 1000000.0f;
  } else if (_activeCmd.type == MotionType::JOINT_PTP) {
    float dj1 = fabsf(_activeCmd.targetJoints.j1 - _segStartJoints.j1);
    float dj2 = fabsf(_activeCmd.targetJoints.j2 - _segStartJoints.j2);
    float dj3 = fabsf(_activeCmd.targetJoints.j3 - _segStartJoints.j3);
    float maxDj = max(dj1, max(dj2, dj3));
    float durationSec = (maxDj > 0.001f) ? (maxDj / _activeCmd.speed) : 0.0f;
    float minJointSec = (maxDj * peakFactor) / MAX_JOINT_SPEED_DPS;
    if (durationSec < minJointSec) durationSec = minJointSec;
    _segDurationUs = durationSec * 1000000.0f;
  }
}

void MotionController::updateActiveSegment() {
  if (_activeCmd.type == MotionType::DWELL) {
    if ((millis() - _dwellStartMs) >= _activeCmd.dwellMs) {
      _hasActive = false;
    }
    return;
  }

  uint32_t nowUs = micros();
  uint32_t dtUs = nowUs - _lastUpdateUs;
  _lastUpdateUs = nowUs;

  // Apply real-time speed override (10% .. 200%)
  _segElapsedUs += (float)dtUs * ((float)_speedOverridePct / 100.0f);

  // Update trajectory interpolation at INTERP_TICK_US
  if ((nowUs - _lastInterpUs) >= INTERP_TICK_US || _segElapsedUs >= _segDurationUs) {
    _lastInterpUs = nowUs;

    float tau = (_segDurationUs > 1.0f) ? (_segElapsedUs / _segDurationUs) : 1.0f;
    if (tau > 1.0f) tau = 1.0f;
    float s = evaluateProfile(tau);

    JointAngles interpJoints;
    if (_activeCmd.type == MotionType::LINEAR_CART) {
      CartesianPos interpCart = {
        _segStartCart.x + (_activeCmd.targetCart.x - _segStartCart.x) * s,
        _segStartCart.y + (_activeCmd.targetCart.y - _segStartCart.y) * s,
        _segStartCart.z + (_activeCmd.targetCart.z - _segStartCart.z) * s
      };
      if (Kinematics::inverse(interpCart, interpJoints) != KinError::OK) {
        interpJoints = {
          _segStartJoints.j1 + (_activeCmd.targetJoints.j1 - _segStartJoints.j1) * s,
          _segStartJoints.j2 + (_activeCmd.targetJoints.j2 - _segStartJoints.j2) * s,
          _segStartJoints.j3 + (_activeCmd.targetJoints.j3 - _segStartJoints.j3) * s
        };
      }
    } else {
      interpJoints = {
        _segStartJoints.j1 + (_activeCmd.targetJoints.j1 - _segStartJoints.j1) * s,
        _segStartJoints.j2 + (_activeCmd.targetJoints.j2 - _segStartJoints.j2) * s,
        _segStartJoints.j3 + (_activeCmd.targetJoints.j3 - _segStartJoints.j3) * s
      };
    }

    StepPos steps = Kinematics::jointsToSteps(interpJoints);
    _steppers.axisX.setTargetSteps(steps.xSteps);
    _steppers.axisY.setTargetSteps(steps.ySteps);
    _steppers.axisZ.setTargetSteps(steps.zSteps);

    if (tau >= 1.0f &&
        _steppers.axisX.isAtTarget() &&
        _steppers.axisY.isAtTarget() &&
        _steppers.axisZ.isAtTarget()) {
      _hasActive = false;
    }
  }
}

void MotionController::stepMotorsTowardTarget() {
  // Pace pulses safely for A4988 & NEMA 17 (min ~180us between steps -> ~5.5 kHz max)
  static uint32_t lastStepUs = 0;
  uint32_t nowUs = micros();
  if ((nowUs - lastStepUs) < 180) return;

  bool stepped = false;
  if (_steppers.axisX.updateOneStepTowardTarget()) stepped = true;
  if (_steppers.axisY.updateOneStepTowardTarget()) stepped = true;
  if (_steppers.axisZ.updateOneStepTowardTarget()) stepped = true;
  if (stepped) lastStepUs = nowUs;
}

void MotionController::startHoming() {
  _teleopActive = false;
  clearQueue();
  _paused = false;
  _isHomed = false;
  _steppers.enable();
  _homingState = HomingState::Y_FAST_SEEK;
  _homingStepCounter = 0;
  _homingLastStepUs = micros();
#if ENABLE_Z_AXIS && !(ENABLE_GRIPPER_SERVO && (GRIPPER_SERVO_PIN == Z_MIN_PIN))
  Serial.println("HOMING: Started two-stage precision homing (Y -> X -> Z)...");
#else
  Serial.println("HOMING: Started two-stage precision homing (Y -> X, Z skipped - Z+ used by Servo or Z disabled)...");
#endif
}

void MotionController::cancelHoming() {
  if (isHoming()) {
    _homingState = HomingState::NONE;
    Serial.println("HOMING: Cancelled.");
  }
}

void MotionController::updateHoming() {
  uint32_t nowUs = micros();

  auto runAxisStage = [&](StepperAxis& axis, EndstopSwitch& sw, int8_t seekDir, int32_t homeSteps,
                          HomingState sFast, HomingState sBack, HomingState sSlow, HomingState sMove,
                          HomingState nextAxisState, const char* axisName) {
    if (_homingState == sFast) {
      if (sw.isTriggeredDebounced()) {
        _homingStepCounter = 0;
        _homingState = sBack;
        return;
      }
      if ((nowUs - _homingLastStepUs) >= HOMING_FAST_DELAY_US) {
        _homingLastStepUs = nowUs;
        axis.stepOnce(seekDir);
        _homingStepCounter++;
        if (_homingStepCounter > HOMING_MAX_SEEK_STEPS) {
          Serial.printf("HOMING ERROR: %s endstop timeout!\r\n", axisName);
          _homingState = HomingState::FAILED;
        }
      }
    } else if (_homingState == sBack) {
      // Dung HOMING_SLOW_DELAY_US khi lui ra de tang mo-men xoan (chong truot buoc truc Y)
      if ((nowUs - _homingLastStepUs) >= HOMING_SLOW_DELAY_US) {
        _homingLastStepUs = nowUs;
        axis.stepOnce(-seekDir);
        _homingStepCounter++;
        if (_homingStepCounter >= HOMING_BACKOFF_STEPS) {
          _homingStepCounter = 0;
          _homingState = sSlow;
        }
      }
    } else if (_homingState == sSlow) {
      if (sw.isTriggeredDebounced()) {
        _homingStepCounter = 0;
        _homingState = sMove;
        return;
      }
      if ((nowUs - _homingLastStepUs) >= HOMING_SLOW_DELAY_US) {
        _homingLastStepUs = nowUs;
        axis.stepOnce(seekDir);
        _homingStepCounter++;
        if (_homingStepCounter > (HOMING_BACKOFF_STEPS * 3)) {
          Serial.printf("HOMING ERROR: %s slow re-probe failed!\r\n", axisName);
          _homingState = HomingState::FAILED;
        }
      }
    } else if (_homingState == sMove) {
      if (_homingStepCounter >= homeSteps) {
        axis.setCurrentSteps(0);
        _homingStepCounter = 0;
        _homingState = nextAxisState;
        return;
      }
      // Soft accel/decel ramp to prevent losing steps when lifting arm to Home pose
      int32_t ramp = (homeSteps / 2 < HOMING_RAMP_STEPS) ? (homeSteps / 2) : HOMING_RAMP_STEPS;
      uint32_t stepDelayUs = HOMING_FAST_DELAY_US;
      if (ramp > 0 && _homingStepCounter < ramp) {
        stepDelayUs = HOMING_RAMP_START_US - (HOMING_RAMP_START_US - HOMING_FAST_DELAY_US) * _homingStepCounter / ramp;
      } else if (ramp > 0 && _homingStepCounter >= (homeSteps - ramp)) {
        int32_t rem = homeSteps - 1 - _homingStepCounter;
        if (rem < 0) rem = 0;
        stepDelayUs = HOMING_RAMP_START_US - (HOMING_RAMP_START_US - HOMING_FAST_DELAY_US) * rem / ramp;
      }
      if ((nowUs - _homingLastStepUs) >= stepDelayUs) {
        _homingLastStepUs = nowUs;
        axis.stepOnce(-seekDir);
        _homingStepCounter++;
      }
    }
  };

  // Exact sequence: 1. Y (Lower) -> 2. X (Upper) -> 3. Z (Base)
  if (_homingState >= HomingState::Y_FAST_SEEK && _homingState <= HomingState::Y_MOVE_HOME) {
    runAxisStage(_steppers.axisY, _endstops.yEndstop, Y_HOME_SEEK_DIR, Y_HOME_STEPS,
                 HomingState::Y_FAST_SEEK, HomingState::Y_BACKOFF, HomingState::Y_SLOW_SEEK, HomingState::Y_MOVE_HOME,
                 HomingState::X_FAST_SEEK, "Y(Lower)");
  } else if (_homingState >= HomingState::X_FAST_SEEK && _homingState <= HomingState::X_MOVE_HOME) {
#if ENABLE_Z_AXIS && !(ENABLE_GRIPPER_SERVO && (GRIPPER_SERVO_PIN == Z_MIN_PIN))
    const HomingState afterXState = HomingState::Z_FAST_SEEK;
#else
    const HomingState afterXState = HomingState::DONE;
#endif
    runAxisStage(_steppers.axisX, _endstops.xEndstop, X_HOME_SEEK_DIR, X_HOME_STEPS,
                 HomingState::X_FAST_SEEK, HomingState::X_BACKOFF, HomingState::X_SLOW_SEEK, HomingState::X_MOVE_HOME,
                 afterXState, "X(Upper)");
  } else if (_homingState >= HomingState::Z_FAST_SEEK && _homingState <= HomingState::Z_MOVE_HOME) {
    runAxisStage(_steppers.axisZ, _endstops.zEndstop, Z_HOME_SEEK_DIR, Z_HOME_STEPS,
                 HomingState::Z_FAST_SEEK, HomingState::Z_BACKOFF, HomingState::Z_SLOW_SEEK, HomingState::Z_MOVE_HOME,
                 HomingState::DONE, "Z(Base)");
  }

  if (_homingState == HomingState::DONE) {
    _steppers.axisX.setCurrentSteps(0);
    _steppers.axisY.setCurrentSteps(0);
    _steppers.axisZ.setCurrentSteps(0);
    resetWorkOffset();
    syncPlannerToCurrentSteps();
    _isHomed = true;
    _homingState = HomingState::NONE;
    Serial.println("HOMING: Complete! Arm is at 90-deg Home pose.");
    printStatusReport();
  }
}

void MotionController::setTeleopJointVel(float v1Dps, float v2Dps, float v3Dps) {
  if (isHoming() || _paused) return;

  bool isZero = (fabsf(v1Dps) < 0.01f && fabsf(v2Dps) < 0.01f && fabsf(v3Dps) < 0.01f);
  if (isZero) {
    if (_teleopActive) {
      _teleopActive = false;
      syncPlannerToCurrentSteps();
    }
    return;
  }

  if (!_teleopActive) {
    clearQueue();
    _steppers.enable();
    _teleopTargetJoints = getCurrentJoints();
    _teleopActive = true;
    _lastUpdateUs = micros();
  }

  _teleopV1 = v1Dps;
  _teleopV2 = v2Dps;
  _teleopV3 = v3Dps;
  _teleopLastCmdMs = millis();
}

void MotionController::update() {
  if (isHoming()) {
    updateHoming();
    return;
  }

  if (_paused) return;

  // Che do lai tu do 3 truc dong thoi (Real-time Joint Teleop)
  if (_teleopActive) {
    if ((millis() - _teleopLastCmdMs) > 350) {
      _teleopActive = false;
      syncPlannerToCurrentSteps();
      return;
    }

    uint32_t nowUs = micros();
    float dtSec = (float)(nowUs - _lastUpdateUs) / 1000000.0f;
    _lastUpdateUs = nowUs;
    if (dtSec > 0.05f) dtSec = 0.05f;

    // Kiem tra gioi han an toan doc lap cho tung khop
    JointAngles test = _teleopTargetJoints;
    test.j1 += _teleopV1 * dtSec;
    if (Kinematics::validateJoints(test) == KinError::OK) _teleopTargetJoints.j1 = test.j1;

    test = _teleopTargetJoints;
    test.j2 += _teleopV2 * dtSec;
    if (Kinematics::validateJoints(test) == KinError::OK) _teleopTargetJoints.j2 = test.j2;

    test = _teleopTargetJoints;
    test.j3 += _teleopV3 * dtSec;
    if (Kinematics::validateJoints(test) == KinError::OK) _teleopTargetJoints.j3 = test.j3;

    StepPos steps = Kinematics::jointsToSteps(_teleopTargetJoints);
    _steppers.axisX.setTargetSteps(steps.xSteps);
    _steppers.axisY.setTargetSteps(steps.ySteps);
    _steppers.axisZ.setTargetSteps(steps.zSteps);

    stepMotorsTowardTarget();
    return;
  }

  if (!_hasActive && _qCount > 0) {
    startNextSegment();
  }

  if (_hasActive) {
    updateActiveSegment();
  }

  stepMotorsTowardTarget();
}

void MotionController::printStatusReport() const {
  StepPos st = getCurrentSteps();
  JointAngles j = Kinematics::stepsToJoints(st);
  CartesianPos m = Kinematics::forward(j);
  CartesianPos w = { m.x - _workOffset.x, m.y - _workOffset.y, m.z - _workOffset.z };

  Serial.printf("POS X:%.2f Y:%.2f Z:%.2f | ANG J1:%.2f J2:%.2f J3:%.2f | STEPS X:%ld Y:%ld Z:%ld | OVR:%u%% Q:%u\r\n",
                w.x, w.y, w.z,
                j.j1, j.j2, j.j3,
                (long)st.xSteps, (long)st.ySteps, (long)st.zSteps,
                _speedOverridePct, _qCount);
}