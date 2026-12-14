#include "teach_auto.h"
#include <Preferences.h>

static Preferences g_prefs;
static const char* NVS_NAMESPACE = "arm4dof_prog";

RobotStateMachine::RobotStateMachine(MotionController& motion, StepperManager& steppers)
  : _motion(motion),
    _steppers(steppers),
    _state(SystemState::IDLE),
    _wpCount(0),
    _wpRevision(0),
    _autoLoop(false),
    _autoIndex(0),
    _autoWaitingMove(false),
    _autoCycleCount(0) {}

void RobotStateMachine::begin() {
  _state = SystemState::IDLE;
  loadFromFlash();
}

const char* RobotStateMachine::getStateName() const {
  switch (_state) {
    case SystemState::IDLE:       return "IDLE";
    case SystemState::HOMING:     return "HOMING";
    case SystemState::MANUAL:     return "MANUAL";
    case SystemState::TEACH:      return "TEACH";
    case SystemState::AUTO_RUN:   return "AUTO_RUN";
    case SystemState::AUTO_PAUSE: return "AUTO_PAUSE";
    case SystemState::ESTOP:      return "ESTOP";
    default:                      return "UNKNOWN";
  }
}

void RobotStateMachine::triggerEStop() {
  _motion.emergencyStop();
  _steppers.disable();
  _state = SystemState::ESTOP;
  Serial.println("!!! ESTOP TRIGGERED - Steppers disabled & queue cleared. Send M999 to reset.");
}

void RobotStateMachine::resetEStop() {
  if (_state == SystemState::ESTOP) {
    _steppers.enable();
    _motion.syncPlannerToCurrentSteps();
    _state = SystemState::IDLE;
    Serial.println("ESTOP RESET: System is IDLE. Recommend running G28 to re-home.");
  }
}

void RobotStateMachine::setMode(SystemState mode) {
  if (_state == SystemState::ESTOP) {
    Serial.println("ERR: Cannot change mode during ESTOP. Send M999 first.");
    return;
  }
  if (_state == SystemState::AUTO_RUN || _state == SystemState::AUTO_PAUSE) {
    autoStop();
  }
  if (mode == SystemState::IDLE || mode == SystemState::MANUAL || mode == SystemState::TEACH) {
    _state = mode;
    _steppers.enable();
    Serial.printf("MODE: Switched to %s\r\n", getStateName());
  }
}

void RobotStateMachine::requestHoming() {
  if (_state == SystemState::ESTOP) {
    Serial.println("ERR: Clear ESTOP (M999) before homing.");
    return;
  }
  if (_state == SystemState::AUTO_RUN || _state == SystemState::AUTO_PAUSE) {
    autoStop();
  }
  _state = SystemState::HOMING;
  _motion.startHoming();
}

KinError RobotStateMachine::jogCartesian(char axis, float deltaMm, float feedMms) {
  if (_state == SystemState::ESTOP) return KinError::UNREACHABLE_GEOMETRY;
  if (_state == SystemState::AUTO_RUN || _state == SystemState::HOMING) return KinError::UNREACHABLE_GEOMETRY;

  _steppers.enable();
  CartesianPos target = _motion.getPlannedMachineCartesian();
  if (axis == 'X' || axis == 'x') target.x += deltaMm;
  else if (axis == 'Y' || axis == 'y') target.y += deltaMm;
  else if (axis == 'Z' || axis == 'z') target.z += deltaMm;
  else return KinError::UNREACHABLE_GEOMETRY;

  return _motion.enqueueLinear(target, feedMms);
}

KinError RobotStateMachine::jogJoint(uint8_t jointIdx, float deltaDeg, float speedDps) {
  if (_state == SystemState::ESTOP) return KinError::UNREACHABLE_GEOMETRY;
  if (_state == SystemState::AUTO_RUN || _state == SystemState::HOMING) return KinError::UNREACHABLE_GEOMETRY;

  _steppers.enable();
  JointAngles target = _motion.getPlannedJoints();
  if (jointIdx == 1) target.j1 += deltaDeg;
  else if (jointIdx == 2) target.j2 += deltaDeg;
  else if (jointIdx == 3) target.j3 += deltaDeg;
  else return KinError::JOINT_LIMIT_EXCEEDED;

  return _motion.enqueueJointPTP(target, speedDps);
}

bool RobotStateMachine::teachAddCurrent(bool jointSpace, float speed, uint32_t dwellMs, int8_t gripperTag) {
  if (_wpCount >= MAX_WAYPOINTS) {
    Serial.printf("TEACH ERR: Waypoint buffer full (%u/%u)\r\n", _wpCount, MAX_WAYPOINTS);
    return false;
  }

  Waypoint wp{};
  wp.isJointSpace = jointSpace;
  wp.joints = _motion.getCurrentJoints();
  wp.cart = _motion.getCurrentMachineCartesian();
  wp.speed = speed;
  wp.dwellMs = dwellMs;
  wp.gripperTag = gripperTag;

  _waypoints[_wpCount++] = wp;
  _wpRevision++;
  Serial.printf("TEACH: Recorded #%u [%s] X:%.1f Y:%.1f Z:%.1f | J1:%.1f J2:%.1f J3:%.1f | F:%.1f D:%lums G:%d\r\n",
                _wpCount - 1,
                wp.isJointSpace ? "JOINT" : "CART",
                wp.cart.x, wp.cart.y, wp.cart.z,
                wp.joints.j1, wp.joints.j2, wp.joints.j3,
                wp.speed, (unsigned long)wp.dwellMs, wp.gripperTag);
  return true;
}

bool RobotStateMachine::teachDelete(int index) {
  if (_wpCount == 0) {
    Serial.println("TEACH: List is already empty.");
    return false;
  }
  if (index < 0) index = _wpCount - 1;
  if (index >= _wpCount) {
    Serial.printf("TEACH ERR: Invalid index %d (count=%u)\r\n", index, _wpCount);
    return false;
  }
  for (int i = index; i < _wpCount - 1; i++) {
    _waypoints[i] = _waypoints[i + 1];
  }
  _wpCount--;
  _wpRevision++;
  Serial.printf("TEACH: Deleted #%d. Remaining waypoints: %u\r\n", index, _wpCount);
  return true;
}

void RobotStateMachine::teachClear() {
  _wpCount = 0;
  _wpRevision++;
  Serial.println("TEACH: Cleared all waypoints in RAM (send TEACH SAVE to overwrite Flash).");
}

void RobotStateMachine::teachList() const {
  Serial.printf("=== TEACH PROGRAM (%u/%u waypoints) ===\r\n", _wpCount, MAX_WAYPOINTS);
  for (uint8_t i = 0; i < _wpCount; i++) {
    const Waypoint& wp = _waypoints[i];
    Serial.printf("  [%02u] %-5s | X:%6.1f Y:%6.1f Z:%6.1f | J1:%6.1f J2:%6.1f J3:%6.1f | F:%5.1f | D:%4lums | G_TAG:%d\r\n",
                  i,
                  wp.isJointSpace ? "JOINT" : "CART",
                  wp.cart.x, wp.cart.y, wp.cart.z,
                  wp.joints.j1, wp.joints.j2, wp.joints.j3,
                  wp.speed, (unsigned long)wp.dwellMs, wp.gripperTag);
  }
}

bool RobotStateMachine::saveToFlash() {
  if (!g_prefs.begin(NVS_NAMESPACE, false)) {
    Serial.println("FLASH ERR: Failed to open NVS namespace for writing.");
    return false;
  }
  if (_wpCount == 0) {
    g_prefs.clear(); // Giải phóng hoàn toàn dữ liệu cũ trong NVS Flash
    g_prefs.end();
    Serial.println("FLASH: Cleared & freed all NVS waypoint storage.");
    return true;
  }
  g_prefs.putUChar("count", _wpCount);
  g_prefs.putBytes("wps", _waypoints, sizeof(Waypoint) * _wpCount);
  g_prefs.end();
  Serial.printf("FLASH: Saved %u waypoints to ESP32 NVS.\r\n", _wpCount);
  return true;
}

bool RobotStateMachine::loadFromFlash() {
  if (!g_prefs.begin(NVS_NAMESPACE, true)) {
    return false;
  }
  uint8_t count = g_prefs.getUChar("count", 0);
  if (count > MAX_WAYPOINTS) count = 0;
  if (count > 0) {
    size_t expected = sizeof(Waypoint) * count;
    size_t readLen = g_prefs.getBytes("wps", _waypoints, expected);
    if (readLen == expected) {
      _wpCount = count;
    } else {
      _wpCount = 0;
    }
  } else {
    _wpCount = 0;
  }
  g_prefs.end();
  _wpRevision++;
  Serial.printf("FLASH: Loaded %u waypoints from ESP32 NVS.\r\n", _wpCount);
  return true;
}

bool RobotStateMachine::autoStart(bool loop) {
  if (_state == SystemState::ESTOP) {
    Serial.println("AUTO ERR: System in ESTOP.");
    return false;
  }
  if (_wpCount == 0) {
    Serial.println("AUTO ERR: No waypoints recorded! Use TEACH ADD or TEACH LOAD first.");
    return false;
  }
  _steppers.enable();
  _motion.clearQueue();
  _motion.resume();
  _autoLoop = loop;
  _autoIndex = 0;
  _autoWaitingMove = false;
  _autoCycleCount = 0;
  _state = SystemState::AUTO_RUN;
  Serial.printf("AUTO: Started (%s) with %u waypoints.\r\n", loop ? "LOOP" : "ONCE", _wpCount);
  return true;
}

void RobotStateMachine::autoPause() {
  if (_state == SystemState::AUTO_RUN) {
    _motion.pause();
    _state = SystemState::AUTO_PAUSE;
    Serial.println("AUTO: Paused.");
  }
}

void RobotStateMachine::autoResume() {
  if (_state == SystemState::AUTO_PAUSE) {
    _motion.resume();
    _state = SystemState::AUTO_RUN;
    Serial.println("AUTO: Resumed.");
  }
}

void RobotStateMachine::autoStop() {
  if (_state == SystemState::AUTO_RUN || _state == SystemState::AUTO_PAUSE) {
    _motion.clearQueue();
    _motion.resume();
    _state = SystemState::IDLE;
    Serial.printf("AUTO: Stopped. Completed cycles: %lu\r\n", (unsigned long)_autoCycleCount);
  }
}

void RobotStateMachine::updateAuto() {
  if (_motion.isBusy()) return;

  if (_autoIndex >= _wpCount) {
    _autoCycleCount++;
    if (_autoLoop) {
      _autoIndex = 0;
      Serial.printf("AUTO: Cycle #%lu complete, looping...\r\n", (unsigned long)_autoCycleCount);
    } else {
      _state = SystemState::IDLE;
      Serial.printf("AUTO: Finished 1 cycle (%u waypoints).\r\n", _wpCount);
      return;
    }
  }

  const Waypoint& wp = _waypoints[_autoIndex];
  KinError err = KinError::OK;
  if (wp.isJointSpace) {
    err = _motion.enqueueJointPTP(wp.joints, wp.speed);
  } else {
    err = _motion.enqueueLinear(wp.cart, wp.speed);
  }

  if (err != KinError::OK) {
    Serial.printf("AUTO ERR: Waypoint #%u failed (%s). Stopping Auto.\r\n", _autoIndex, Kinematics::errorToString(err));
    autoStop();
    return;
  }

  if (wp.gripperTag >= 0) {
    _motion.enqueueGripperHook(wp.gripperTag);
  }
  if (wp.dwellMs > 0) {
    _motion.enqueueDwell(wp.dwellMs);
  }

  Serial.printf("AUTO: Executing waypoint #%u/%u...\r\n", _autoIndex + 1, _wpCount);
  _autoIndex++;
}

void RobotStateMachine::update() {
  if (_state == SystemState::HOMING) {
    if (!_motion.isHoming()) {
      if (_motion.getHomingState() == HomingState::FAILED) {
        _state = SystemState::IDLE;
        Serial.println("STATE: Homing failed -> returned to IDLE.");
      } else {
        _state = SystemState::IDLE;
      }
    }
  } else if (_state == SystemState::AUTO_RUN) {
    updateAuto();
  }
}
