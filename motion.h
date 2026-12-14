#pragma once
#include <Arduino.h>
#include "config.h"
#include "kinematics.h"
#include "stepper_driver.h"
#include "endstop.h"

enum class SpeedProfile : uint8_t {
  FLAT = 0,
  TRAPEZOIDAL = 1,
  COSINE = 2,
  SCURVE_QUINTIC = 3   // Minimum-jerk 5th-order polynomial (default)
};

enum class MotionType : uint8_t {
  LINEAR_CART = 0,     // Straight line in Cartesian space (IK at 4 kHz)
  JOINT_PTP = 1,       // Synchronized Point-to-Point in Joint space
  DWELL = 2,           // Non-blocking pause (G4)
  GRIPPER_HOOK = 3,    // Legacy tag event (0=open, 1=close)
  GRIPPER_SERVO = 4    // Direct servo angle + smooth ramp speed (synchronized in queue)
};

struct MotionCmd {
  MotionType type;
  CartesianPos targetCart;
  JointAngles targetJoints;
  float speed;         // mm/s for LINEAR_CART, deg/s for JOINT_PTP
  uint32_t dwellMs;
  int8_t gripperTag;   // Legacy tag (0=open, 1=close)
  float gripperAngle;  // Target servo angle (deg) for GRIPPER_SERVO
  float gripperRampDps;// Servo ramp speed (deg/s) for GRIPPER_SERVO
};

enum class HomingState : uint8_t {
  NONE = 0,
  Y_FAST_SEEK, Y_BACKOFF, Y_SLOW_SEEK, Y_MOVE_HOME,
  X_FAST_SEEK, X_BACKOFF, X_SLOW_SEEK, X_MOVE_HOME,
  Z_FAST_SEEK, Z_BACKOFF, Z_SLOW_SEEK, Z_MOVE_HOME,
  DONE,
  FAILED
};

// Callbacks for synchronized gripper execution in the motion queue
typedef void (*GripperHookCallback)(int8_t tag);
typedef void (*GripperActionCallback)(float angleDeg, float rampDps);

class MotionController {
public:
  MotionController(StepperManager& steppers, EndstopManager& endstops);

  void begin();
  void update(); // Call as fast as possible in loop()

  // Motion enqueueing (returns KinError::OK or specific validation error)
  KinError enqueueLinear(const CartesianPos& target, float feedrateMms);
  KinError enqueueJointPTP(const JointAngles& target, float speedDps);
  KinError enqueueArcXY(const CartesianPos& target, float offsetI, float offsetJ, bool clockwise, float feedrateMms);
  bool enqueueDwell(uint32_t dwellMs);
  bool enqueueGripperHook(int8_t tag);
  bool enqueueGripperServo(float angleDeg, float rampDps = GRIPPER_DEFAULT_RAMP_DPS);

  // Two-stage precision homing (non-blocking)
  void startHoming();
  void cancelHoming();
  bool isHoming() const { return _homingState != HomingState::NONE && _homingState != HomingState::DONE && _homingState != HomingState::FAILED; }
  bool isHomed() const { return _isHomed; }
  HomingState getHomingState() const { return _homingState; }

  // Queue & execution control
  bool isBusy() const;
  bool isQueueFull() const;
  uint8_t getQueueCount() const { return _qCount; }
  void clearQueue();
  void pause();
  void resume();
  bool isPaused() const { return _paused; }
  void emergencyStop();

  // Real-time 3-axis simultaneous Joint Teleop (deg/s)
  void setTeleopJointVel(float v1Dps, float v2Dps, float v3Dps);

  // Configuration
  void setSpeedProfile(SpeedProfile profile) { _profile = profile; }
  SpeedProfile getSpeedProfile() const { return _profile; }
  void setSpeedOverride(uint16_t percent); // 10% .. 200%
  uint16_t getSpeedOverride() const { return _speedOverridePct; }
  void setGripperHookCallback(GripperHookCallback cb) { _gripperHookCb = cb; }
  void setGripperActionCallback(GripperActionCallback cb) { _gripperActionCb = cb; }

  // Work coordinate offsets (G92) & Absolute/Relative mode (G90/G91)
  void setRelativeMode(bool rel) { _relativeMode = rel; }
  bool isRelativeMode() const { return _relativeMode; }
  void setWorkOffset(const CartesianPos& offset) { _workOffset = offset; }
  void resetWorkOffset() { _workOffset = {0.0f, 0.0f, 0.0f}; }
  CartesianPos getWorkOffset() const { return _workOffset; }

  // Real-time feedback (always derived from true stepper step counters!)
  StepPos getCurrentSteps() const;
  JointAngles getCurrentJoints() const;
  CartesianPos getCurrentMachineCartesian() const;
  CartesianPos getCurrentWorkCartesian() const;

  // Planned end-of-queue pose (for chained relative moves & arcs)
  CartesianPos getPlannedMachineCartesian() const { return _plannedCart; }
  JointAngles getPlannedJoints() const { return _plannedJoints; }

  // Synchronize planner pose with actual current steps (used after G28 or M18/re-enable)
  void syncPlannerToCurrentSteps();

  void printStatusReport() const;

private:
  StepperManager& _steppers;
  EndstopManager& _endstops;

  // Ring buffer
  MotionCmd _queue[MOTION_QUEUE_SIZE];
  uint8_t _qHead;
  uint8_t _qTail;
  uint8_t _qCount;

  // Active segment state
  bool _hasActive;
  MotionCmd _activeCmd;
  CartesianPos _segStartCart;
  JointAngles _segStartJoints;
  float _segDurationUs;
  float _segElapsedUs;
  uint32_t _lastUpdateUs;
  uint32_t _lastInterpUs;
  uint32_t _dwellStartMs;

  // Planned pose at tail of queue
  CartesianPos _plannedCart;
  JointAngles _plannedJoints;

  // Modes & settings
  SpeedProfile _profile;
  uint16_t _speedOverridePct;
  bool _paused;
  bool _relativeMode;
  CartesianPos _workOffset;
  GripperHookCallback _gripperHookCb;
  GripperActionCallback _gripperActionCb;

  // Homing state machine
  HomingState _homingState;
  bool _isHomed;
  uint32_t _homingLastStepUs;
  int32_t _homingStepCounter;

  // Real-time Joint Teleop state
  bool _teleopActive = false;
  float _teleopV1 = 0.0f;
  float _teleopV2 = 0.0f;
  float _teleopV3 = 0.0f;
  uint32_t _teleopLastCmdMs = 0;
  JointAngles _teleopTargetJoints = {0.0f, 90.0f, 0.0f};

  bool pushQueue(const MotionCmd& cmd);
  bool popQueue(MotionCmd& out);
  float evaluateProfile(float tau) const;
  void startNextSegment();
  void updateActiveSegment();
  void updateHoming();
  void stepMotorsTowardTarget();
};