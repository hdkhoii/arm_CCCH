#pragma once
#include <Arduino.h>
#include "config.h"
#include "motion.h"

enum class SystemState : uint8_t {
  IDLE = 0,
  HOMING,
  MANUAL,
  TEACH,
  AUTO_RUN,
  AUTO_PAUSE,
  ESTOP
};

struct Waypoint {
  bool isJointSpace;     // false = Cartesian linear (G0), true = Joint PTP (J0)
  CartesianPos cart;
  JointAngles joints;
  float speed;           // mm/s or deg/s
  uint32_t dwellMs;      // pause after reaching point
  int8_t gripperTag;     // passive metadata for external gripper team (NO servo control here)
};

class RobotStateMachine {
public:
  RobotStateMachine(MotionController& motion, StepperManager& steppers);

  void begin();
  void update();

  // State queries & transitions
  SystemState getState() const { return _state; }
  const char* getStateName() const;
  bool isEStop() const { return _state == SystemState::ESTOP; }

  void triggerEStop();
  void resetEStop();
  void setMode(SystemState mode); // IDLE, MANUAL, TEACH

  // Homing trigger
  void requestHoming();

  // Manual Jogging (safe with workspace & joint limits)
  KinError jogCartesian(char axis, float deltaMm, float feedMms = DEFAULT_JOG_SPEED_MMS);
  KinError jogJoint(uint8_t jointIdx, float deltaDeg, float speedDps = DEFAULT_JOG_SPEED_DPS);

  // Teach / Record API
  bool teachAddCurrent(bool jointSpace = false, float speed = DEFAULT_FEEDRATE_MMS, uint32_t dwellMs = 300, int8_t gripperTag = -1);
  bool teachDelete(int index); // index < 0 deletes last
  void teachClear();
  void teachList() const;
  uint8_t getWaypointCount() const { return _wpCount; }
  const Waypoint* getWaypoint(uint8_t index) const { return (index < _wpCount) ? &_waypoints[index] : nullptr; }
  uint32_t getWaypointRevision() const { return _wpRevision; }
  uint8_t getAutoIndex() const { return _autoIndex; }
  bool isAutoLoop() const { return _autoLoop; }

  // Persistent Flash Storage (ESP32 NVS Preferences)
  bool saveToFlash();
  bool loadFromFlash();

  // Auto Playback API
  bool autoStart(bool loop);
  void autoPause();
  void autoResume();
  void autoStop();
  uint32_t getAutoCycleCount() const { return _autoCycleCount; }

private:
  MotionController& _motion;
  StepperManager& _steppers;

  SystemState _state;
  Waypoint _waypoints[MAX_WAYPOINTS];
  uint8_t _wpCount;
  uint32_t _wpRevision;

  // Auto execution tracking
  bool _autoLoop;
  uint8_t _autoIndex;
  bool _autoWaitingMove;
  uint32_t _autoCycleCount;

  void updateAuto();
};
