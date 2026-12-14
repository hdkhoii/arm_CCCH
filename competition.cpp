#include "competition.h"
#include <Preferences.h>
#include <math.h>

static Preferences g_compPrefs;
static const char* COMP_NVS_NS = "arm4dof_comp";

static const char* OBJ_NAMES[COMP_NUM_OBJECTS] = {
  "ROUND",
  "CUBE",
  "HEX",
  "PRISM",
  "EGG"
};

CompetitionManager::CompetitionManager(MotionController& motion, StepperManager& steppers, GripperServo& gripper)
  : _motion(motion),
    _steppers(steppers),
    _gripper(gripper),
    _zClearance(COMP_DEFAULT_Z_CLEARANCE),
    _preLandMm(COMP_DEFAULT_PRELAND_MM),
    _returnHomeAfter(true),
    _rev(1),
    _runState(CompRunState::IDLE),
    _phase(CompPhase::PH_IDLE),
    _singleMode(false),
    _activeSlot(0),
    _completedCount(0),
    _totalRunCount(0),
    _runStartMs(0),
    _runEndMs(0) {
  resetDefaults();
}

void CompetitionManager::begin() {
  resetDefaults();
  loadFromFlash();
}

void CompetitionManager::resetDefaults() {
  _zClearance = COMP_DEFAULT_Z_CLEARANCE;
  _preLandMm = COMP_DEFAULT_PRELAND_MM;
  _returnHomeAfter = true;

  for (uint8_t i = 0; i < COMP_NUM_OBJECTS; i++) {
    bool isDelicate = (i == 0 || i == 4); // 1:ROUND and 5:EGG
    _slots[i].pickPos = {0.0f, INITIAL_Y, 20.0f};
    _slots[i].placePos = {0.0f, INITIAL_Y, 20.0f};
    _slots[i].pickSet = false;
    _slots[i].placeSet = false;
    _slots[i].enabled = true;
    _slots[i].delicate = isDelicate;
    _slots[i].gripCloseDeg = (uint8_t)lroundf(_gripper.getCloseAngle());
    _slots[i].gripOpenDeg  = (uint8_t)lroundf(_gripper.getOpenAngle());
    _slots[i].travelSpeed  = isDelicate ? COMP_DELICATE_TRAVEL_MMS : COMP_NORMAL_TRAVEL_MMS;
    _slots[i].approachSpeed = isDelicate ? COMP_DELICATE_APPROACH_MMS : COMP_NORMAL_APPROACH_MMS;
    _slots[i].gripDwellMs  = COMP_DEFAULT_GRIP_DWELL_MS;
  }
  _rev++;
}

const char* CompetitionManager::getObjectName(uint8_t idx0) {
  return (idx0 < COMP_NUM_OBJECTS) ? OBJ_NAMES[idx0] : "UNKNOWN";
}

const char* CompetitionManager::getRunStateName() const {
  switch (_runState) {
    case CompRunState::IDLE:    return "IDLE";
    case CompRunState::RUNNING: return "RUNNING";
    case CompRunState::PAUSED:  return "PAUSED";
    case CompRunState::DONE:    return "DONE";
    case CompRunState::ERROR:   return "ERROR";
    default:                    return "UNKNOWN";
  }
}

const char* CompetitionManager::getPhaseName() const {
  switch (_phase) {
    case CompPhase::PH_IDLE:           return "IDLE";
    case CompPhase::PH_OPEN_PRE:       return "OPEN_GRIP";
    case CompPhase::PH_APPROACH_PICK:  return "APPROACH_PICK";
    case CompPhase::PH_PRELAND_PICK:   return "DESCEND_PICK";
    case CompPhase::PH_DESCEND_PICK:   return "SOFT_LAND_PICK";
    case CompPhase::PH_GRIP_CLOSE:     return "GRIP_CLOSE";
    case CompPhase::PH_RETRACT_PICK:   return "LIFT_OBJECT";
    case CompPhase::PH_APPROACH_PLACE: return "TRANSIT_TRAY";
    case CompPhase::PH_PRELAND_PLACE:  return "DESCEND_TRAY";
    case CompPhase::PH_DESCEND_PLACE:  return "SOFT_LAND_TRAY";
    case CompPhase::PH_GRIP_OPEN:      return "RELEASE_OBJECT";
    case CompPhase::PH_RETRACT_PLACE:  return "RETRACT_TRAY";
    case CompPhase::PH_RETURN_HOME:    return "RETURN_HOME";
    default:                           return "UNKNOWN";
  }
}

uint32_t CompetitionManager::getElapsedMs() const {
  if (_runState == CompRunState::RUNNING || _runState == CompRunState::PAUSED) {
    return millis() - _runStartMs;
  }
  if (_runEndMs >= _runStartMs && _runStartMs > 0) {
    return _runEndMs - _runStartMs;
  }
  return 0;
}

float CompetitionManager::computeSafeZ(const CompSlot& s) const {
  float topZ = max(s.pickPos.z, s.placePos.z) + _zClearance;
  if (topZ > (Z_MAX - 5.0f)) topZ = Z_MAX - 5.0f;
  if (topZ < (Z_MIN + 20.0f)) topZ = Z_MIN + 20.0f;
  return topZ;
}

bool CompetitionManager::setPickCurrent(uint8_t idx0) {
  if (idx0 >= COMP_NUM_OBJECTS) return false;
  CartesianPos cur = _motion.getCurrentMachineCartesian();
  _slots[idx0].pickPos = cur;
  _slots[idx0].pickSet = true;
  _rev++;
  Serial.printf("COMP: Slot #%u (%s) PICK set -> X:%.1f Y:%.1f Z:%.1f\r\n",
                idx0 + 1, OBJ_NAMES[idx0], cur.x, cur.y, cur.z);
  return true;
}

bool CompetitionManager::setPlaceCurrent(uint8_t idx0) {
  if (idx0 >= COMP_NUM_OBJECTS) return false;
  CartesianPos cur = _motion.getCurrentMachineCartesian();
  _slots[idx0].placePos = cur;
  _slots[idx0].placeSet = true;
  _rev++;
  Serial.printf("COMP: Slot #%u (%s) PLACE set -> X:%.1f Y:%.1f Z:%.1f\r\n",
                idx0 + 1, OBJ_NAMES[idx0], cur.x, cur.y, cur.z);
  return true;
}

bool CompetitionManager::setSlotGripClose(uint8_t idx0, uint8_t deg) {
  if (idx0 >= COMP_NUM_OBJECTS) return false;
  if (deg > 180) deg = 180;
  _slots[idx0].gripCloseDeg = deg;
  _rev++;
  Serial.printf("COMP: Slot #%u (%s) gripCloseDeg = %u\r\n", idx0 + 1, OBJ_NAMES[idx0], deg);
  return true;
}

bool CompetitionManager::setSlotEnabled(uint8_t idx0, bool en) {
  if (idx0 >= COMP_NUM_OBJECTS) return false;
  _slots[idx0].enabled = en;
  _rev++;
  Serial.printf("COMP: Slot #%u (%s) %s\r\n", idx0 + 1, OBJ_NAMES[idx0], en ? "ENABLED" : "DISABLED");
  return true;
}

bool CompetitionManager::setSlotDelicate(uint8_t idx0, bool delicate) {
  if (idx0 >= COMP_NUM_OBJECTS) return false;
  _slots[idx0].delicate = delicate;
  _slots[idx0].travelSpeed   = delicate ? COMP_DELICATE_TRAVEL_MMS : COMP_NORMAL_TRAVEL_MMS;
  _slots[idx0].approachSpeed = delicate ? COMP_DELICATE_APPROACH_MMS : COMP_NORMAL_APPROACH_MMS;
  _rev++;
  Serial.printf("COMP: Slot #%u (%s) mode = %s\r\n", idx0 + 1, OBJ_NAMES[idx0], delicate ? "DELICATE" : "FAST");
  return true;
}

void CompetitionManager::setZClearance(float mm) {
  if (mm < 10.0f) mm = 10.0f;
  if (mm > 120.0f) mm = 120.0f;
  _zClearance = mm;
  _rev++;
  Serial.printf("COMP: Z Clearance = %.1f mm\r\n", _zClearance);
}

void CompetitionManager::setPreLandMm(float mm) {
  if (mm < 0.0f) mm = 0.0f;
  if (mm > 40.0f) mm = 40.0f;
  _preLandMm = mm;
  _rev++;
  Serial.printf("COMP: Soft-Land height = %.1f mm\r\n", _preLandMm);
}

bool CompetitionManager::interpolateTrayLine() {
  if (!_slots[0].placeSet || !_slots[COMP_NUM_OBJECTS - 1].placeSet) {
    Serial.println("COMP ERR: Set Slot #1 (ROUND) and Slot #5 (EGG) PLACE positions first!");
    return false;
  }
  const CartesianPos& p0 = _slots[0].placePos;
  const CartesianPos& p4 = _slots[COMP_NUM_OBJECTS - 1].placePos;

  for (uint8_t i = 1; i < COMP_NUM_OBJECTS - 1; i++) {
    float t = (float)i / (float)(COMP_NUM_OBJECTS - 1);
    _slots[i].placePos.x = p0.x + (p4.x - p0.x) * t;
    _slots[i].placePos.y = p0.y + (p4.y - p0.y) * t;
    _slots[i].placePos.z = p0.z + (p4.z - p0.z) * t;
    _slots[i].placeSet = true;
    Serial.printf("COMP INTERP: Slot #%u (%s) PLACE -> X:%.1f Y:%.1f Z:%.1f\r\n",
                  i + 1, OBJ_NAMES[i],
                  _slots[i].placePos.x, _slots[i].placePos.y, _slots[i].placePos.z);
  }
  _rev++;
  Serial.println("COMP: Linear tray interpolation done! Use Go Place on #2-#4 to verify & fine-tune.");
  return true;
}

KinError CompetitionManager::executeSafeMoveTo(const CartesianPos& dest, float travelSpd, float approachSpd) {
  _steppers.enable();
  CartesianPos cur = _motion.getPlannedMachineCartesian();
  float safeZ = max(cur.z, dest.z) + _zClearance;
  if (safeZ > (Z_MAX - 5.0f)) safeZ = Z_MAX - 5.0f;

  // 1. Lift straight up to safeZ if currently lower
  if (cur.z < safeZ - 2.0f) {
    CartesianPos up = { cur.x, cur.y, safeZ };
    KinError err = _motion.enqueueLinear(up, travelSpd);
    if (err != KinError::OK) return err;
  }
  // 2. Transit horizontally at safeZ to (dest.x, dest.y, safeZ)
  CartesianPos over = { dest.x, dest.y, safeZ };
  KinError err = _motion.enqueueLinear(over, travelSpd);
  if (err != KinError::OK) return err;

  // 3. Descend straight down to destination
  err = _motion.enqueueLinear(dest, approachSpd);
  return err;
}

KinError CompetitionManager::goToPickSafe(uint8_t idx0) {
  if (idx0 >= COMP_NUM_OBJECTS || !_slots[idx0].pickSet) return KinError::UNREACHABLE_GEOMETRY;
  if (isRunning()) return KinError::UNREACHABLE_GEOMETRY;
  Serial.printf("COMP: Safe-Z moving to Slot #%u (%s) PICK...\r\n", idx0 + 1, OBJ_NAMES[idx0]);
  return executeSafeMoveTo(_slots[idx0].pickPos, 65.0f, 35.0f);
}

KinError CompetitionManager::goToPlaceSafe(uint8_t idx0) {
  if (idx0 >= COMP_NUM_OBJECTS || !_slots[idx0].placeSet) return KinError::UNREACHABLE_GEOMETRY;
  if (isRunning()) return KinError::UNREACHABLE_GEOMETRY;
  Serial.printf("COMP: Safe-Z moving to Slot #%u (%s) PLACE...\r\n", idx0 + 1, OBJ_NAMES[idx0]);
  return executeSafeMoveTo(_slots[idx0].placePos, 65.0f, 35.0f);
}

bool CompetitionManager::validateSlot(uint8_t idx0, bool printReport) const {
  if (idx0 >= COMP_NUM_OBJECTS) return false;
  const CompSlot& s = _slots[idx0];
  if (!s.pickSet || !s.placeSet) {
    if (printReport) {
      Serial.printf("  [FAIL] #%u %-5s : Missing %s%s\r\n",
                    idx0 + 1, OBJ_NAMES[idx0],
                    !s.pickSet ? "PICK " : "",
                    !s.placeSet ? "PLACE" : "");
    }
    return false;
  }

  float safeZ = computeSafeZ(s);
  CartesianPos pts[6] = {
    { s.pickPos.x,  s.pickPos.y,  safeZ },
    { s.pickPos.x,  s.pickPos.y,  min(safeZ, s.pickPos.z + _preLandMm) },
    s.pickPos,
    { s.placePos.x, s.placePos.y, safeZ },
    { s.placePos.x, s.placePos.y, min(safeZ, s.placePos.z + _preLandMm) },
    s.placePos
  };
  const char* labels[6] = { "PICK_SAFE", "PICK_PRE", "PICK", "PLACE_SAFE", "PLACE_PRE", "PLACE" };

  JointAngles j{};
  for (int k = 0; k < 6; k++) {
    KinError err = Kinematics::inverse(pts[k], j);
    if (err != KinError::OK) {
      if (printReport) {
        Serial.printf("  [FAIL] #%u %-5s @ %s (%.1f,%.1f,%.1f): %s\r\n",
                      idx0 + 1, OBJ_NAMES[idx0], labels[k],
                      pts[k].x, pts[k].y, pts[k].z, Kinematics::errorToString(err));
      }
      return false;
    }
  }
  if (printReport) {
    Serial.printf("  [PASS] #%u %-5s | SafeZ:%.1f | Grip:%u deg | %s\r\n",
                  idx0 + 1, OBJ_NAMES[idx0], safeZ, s.gripCloseDeg,
                  s.delicate ? "DELICATE" : "FAST");
  }
  return true;
}

bool CompetitionManager::validateAll(bool printReport) const {
  if (printReport) Serial.println("=== PRE-FLIGHT TRAJECTORY CHECK (5 OBJECTS) ===");
  uint8_t enabledCnt = 0;
  uint8_t passCnt = 0;
  for (uint8_t i = 0; i < COMP_NUM_OBJECTS; i++) {
    if (!_slots[i].enabled) {
      if (printReport) Serial.printf("  [SKIP] #%u %-5s (disabled)\r\n", i + 1, OBJ_NAMES[i]);
      continue;
    }
    enabledCnt++;
    if (validateSlot(i, printReport)) passCnt++;
  }
  bool ok = (enabledCnt > 0 && passCnt == enabledCnt);
  if (printReport) {
    Serial.printf("=== RESULT: %u/%u PASSED (%s) ===\r\n", passCnt, enabledCnt, ok ? "READY TO RUN!" : "FIX ERRORS FIRST");
  }
  return ok;
}

bool CompetitionManager::startRunAll() {
  if (!validateAll(true)) {
    _runState = CompRunState::ERROR;
    return false;
  }
  _steppers.enable();
  _motion.clearQueue();
  _motion.resume();
  _motion.setSpeedProfile(SpeedProfile::SCURVE_QUINTIC); // Always enforce Quintic S-Curve for competition!

  _singleMode = false;
  _completedCount = 0;
  _totalRunCount = 0;
  for (uint8_t i = 0; i < COMP_NUM_OBJECTS; i++) {
    if (_slots[i].enabled) _totalRunCount++;
  }
  _activeSlot = 0;
  while (_activeSlot < COMP_NUM_OBJECTS && !_slots[_activeSlot].enabled) _activeSlot++;

  _runStartMs = millis();
  _runEndMs = 0;
  _runState = CompRunState::RUNNING;
  _phase = CompPhase::PH_OPEN_PRE;
  Serial.printf("COMP AUTO: Started FULL 5-OBJECT RUN (%u enabled, Quintic S-Curve)!\r\n", _totalRunCount);
  return true;
}

bool CompetitionManager::startRunSingle(uint8_t idx0) {
  if (idx0 >= COMP_NUM_OBJECTS) return false;
  if (!validateSlot(idx0, true)) {
    _runState = CompRunState::ERROR;
    return false;
  }
  _steppers.enable();
  _motion.clearQueue();
  _motion.resume();
  _motion.setSpeedProfile(SpeedProfile::SCURVE_QUINTIC);

  _singleMode = true;
  _completedCount = 0;
  _totalRunCount = 1;
  _activeSlot = idx0;
  _runStartMs = millis();
  _runEndMs = 0;
  _runState = CompRunState::RUNNING;
  _phase = CompPhase::PH_OPEN_PRE;
  Serial.printf("COMP AUTO: Testing single object #%u (%s)...\r\n", idx0 + 1, OBJ_NAMES[idx0]);
  return true;
}

void CompetitionManager::pause() {
  if (_runState == CompRunState::RUNNING) {
    _motion.pause();
    _runState = CompRunState::PAUSED;
    Serial.println("COMP AUTO: Paused.");
  }
}

void CompetitionManager::resume() {
  if (_runState == CompRunState::PAUSED) {
    _motion.resume();
    _runState = CompRunState::RUNNING;
    Serial.println("COMP AUTO: Resumed.");
  }
}

void CompetitionManager::stop() {
  if (_runState == CompRunState::RUNNING || _runState == CompRunState::PAUSED) {
    _motion.clearQueue();
    _motion.resume();
    _runEndMs = millis();
    _runState = CompRunState::IDLE;
    _phase = CompPhase::PH_IDLE;
    Serial.println("COMP AUTO: Stopped.");
  }
}

bool CompetitionManager::advanceToNextEnabledSlot() {
  if (_singleMode) return false;
  _activeSlot++;
  while (_activeSlot < COMP_NUM_OBJECTS && !_slots[_activeSlot].enabled) {
    _activeSlot++;
  }
  return (_activeSlot < COMP_NUM_OBJECTS);
}

void CompetitionManager::update() {
  if (_runState != CompRunState::RUNNING) return;
  if (_motion.isBusy()) return;

  const CompSlot& s = _slots[_activeSlot];
  float safeZ = computeSafeZ(s);
  float openDeg = _gripper.getOpenAngle();
  float closeDeg = (float)s.gripCloseDeg;
  float rampDps = s.delicate ? GRIPPER_DELICATE_RAMP_DPS : GRIPPER_DEFAULT_RAMP_DPS;

  KinError err = KinError::OK;

  switch (_phase) {
    case CompPhase::PH_OPEN_PRE: {
      Serial.printf("COMP [%u/%u] #%u %s -> Approach Pick\r\n",
                    _completedCount + 1, _totalRunCount, _activeSlot + 1, OBJ_NAMES[_activeSlot]);
      _motion.enqueueGripperServo(openDeg, GRIPPER_DEFAULT_RAMP_DPS);
      // Lift current Z first if needed so we never drag across table/tray
      CartesianPos cur = _motion.getPlannedMachineCartesian();
      if (cur.z < safeZ - 2.0f) {
        err = _motion.enqueueLinear({ cur.x, cur.y, safeZ }, s.travelSpeed);
      }
      _phase = CompPhase::PH_APPROACH_PICK;
      break;
    }

    case CompPhase::PH_APPROACH_PICK:
      err = _motion.enqueueLinear({ s.pickPos.x, s.pickPos.y, safeZ }, s.travelSpeed);
      _phase = CompPhase::PH_PRELAND_PICK;
      break;

    case CompPhase::PH_PRELAND_PICK: {
      float preZ = min(safeZ, s.pickPos.z + _preLandMm);
      if (preZ > s.pickPos.z + 1.0f) {
        err = _motion.enqueueLinear({ s.pickPos.x, s.pickPos.y, preZ }, s.travelSpeed * 0.72f);
      }
      _phase = CompPhase::PH_DESCEND_PICK;
      break;
    }

    case CompPhase::PH_DESCEND_PICK:
      err = _motion.enqueueLinear(s.pickPos, s.approachSpeed);
      _phase = CompPhase::PH_GRIP_CLOSE;
      break;

    case CompPhase::PH_GRIP_CLOSE:
      _motion.enqueueGripperServo(closeDeg, rampDps);
      _motion.enqueueDwell(s.gripDwellMs);
      _phase = CompPhase::PH_RETRACT_PICK;
      break;

    case CompPhase::PH_RETRACT_PICK:
      err = _motion.enqueueLinear({ s.pickPos.x, s.pickPos.y, safeZ }, s.travelSpeed * 0.80f);
      _phase = CompPhase::PH_APPROACH_PLACE;
      break;

    case CompPhase::PH_APPROACH_PLACE:
      err = _motion.enqueueLinear({ s.placePos.x, s.placePos.y, safeZ }, s.travelSpeed);
      _phase = CompPhase::PH_PRELAND_PLACE;
      break;

    case CompPhase::PH_PRELAND_PLACE: {
      float preZ = min(safeZ, s.placePos.z + _preLandMm);
      if (preZ > s.placePos.z + 1.0f) {
        err = _motion.enqueueLinear({ s.placePos.x, s.placePos.y, preZ }, s.travelSpeed * 0.72f);
      }
      _phase = CompPhase::PH_DESCEND_PLACE;
      break;
    }

    case CompPhase::PH_DESCEND_PLACE:
      err = _motion.enqueueLinear(s.placePos, s.approachSpeed);
      _phase = CompPhase::PH_GRIP_OPEN;
      break;

    case CompPhase::PH_GRIP_OPEN:
      _motion.enqueueGripperServo(openDeg, GRIPPER_DEFAULT_RAMP_DPS);
      _motion.enqueueDwell(s.gripDwellMs);
      _phase = CompPhase::PH_RETRACT_PLACE;
      break;

    case CompPhase::PH_RETRACT_PLACE:
      err = _motion.enqueueLinear({ s.placePos.x, s.placePos.y, safeZ }, s.travelSpeed * 0.85f);
      _completedCount++;
      if (advanceToNextEnabledSlot()) {
        _phase = CompPhase::PH_OPEN_PRE;
      } else if (_returnHomeAfter) {
        _phase = CompPhase::PH_RETURN_HOME;
      } else {
        _runEndMs = millis();
        _runState = CompRunState::DONE;
        _phase = CompPhase::PH_IDLE;
        Serial.printf("COMPETITION COMPLETE: %u/%u objects placed in %.2f s!\r\n",
                      _completedCount, _totalRunCount, getElapsedMs() / 1000.0f);
      }
      break;

    case CompPhase::PH_RETURN_HOME:
      err = _motion.enqueueLinear(Kinematics::getHomeCartesian(), COMP_NORMAL_TRAVEL_MMS);
      _runEndMs = millis();
      _runState = CompRunState::DONE;
      _phase = CompPhase::PH_IDLE;
      Serial.printf("COMPETITION COMPLETE: %u/%u objects placed in %.2f s (returning Home)!\r\n",
                    _completedCount, _totalRunCount, getElapsedMs() / 1000.0f);
      break;

    default:
      _runState = CompRunState::IDLE;
      break;
  }

  if (err != KinError::OK) {
    Serial.printf("COMP ERR: Slot #%u (%s) phase %s failed (%s)!\r\n",
                  _activeSlot + 1, OBJ_NAMES[_activeSlot], getPhaseName(),
                  Kinematics::errorToString(err));
    _runEndMs = millis();
    _runState = CompRunState::ERROR;
    _phase = CompPhase::PH_IDLE;
  }
}

bool CompetitionManager::saveToFlash() {
  if (!g_compPrefs.begin(COMP_NVS_NS, false)) {
    Serial.println("COMP FLASH ERR: Cannot open NVS.");
    return false;
  }
  g_compPrefs.putFloat("zClr", _zClearance);
  g_compPrefs.putFloat("preL", _preLandMm);
  g_compPrefs.putBool("retH", _returnHomeAfter);
  bool saved = g_compPrefs.putBytes("slotsV2", _slots, sizeof(_slots)) == sizeof(_slots);
  g_compPrefs.end();
  if (!saved || !_gripper.saveCalibration()) return false;
  Serial.println("COMP FLASH: Saved all 5 objects & gripper calibration to ESP32 NVS.");
  return true;
}

bool CompetitionManager::loadFromFlash() {
  if (!g_compPrefs.begin(COMP_NVS_NS, true)) return false;
  bool legacy = !g_compPrefs.isKey("slotsV2");
  if (!legacy || g_compPrefs.getUChar("ver", 0) == 1) {
    _zClearance = g_compPrefs.getFloat("zClr", COMP_DEFAULT_Z_CLEARANCE);
    _preLandMm  = g_compPrefs.getFloat("preL", COMP_DEFAULT_PRELAND_MM);
    _returnHomeAfter = g_compPrefs.getBool("retH", true);
    size_t readLen = g_compPrefs.getBytes(legacy ? "slots" : "slotsV2", _slots, sizeof(_slots));
    if (readLen != sizeof(_slots)) {
      g_compPrefs.end();
      resetDefaults();
      return false;
    }
    if (legacy) {
      for (auto& slot : _slots) {
        if (slot.gripCloseDeg > slot.gripOpenDeg) {
          // Mirror the original closing travel around the corrected open position.
          int angle = lroundf(_gripper.getOpenAngle()) - (slot.gripCloseDeg - slot.gripOpenDeg);
          slot.gripCloseDeg = constrain(angle, 0, 180);
          slot.gripOpenDeg = lroundf(_gripper.getOpenAngle());
        }
      }
    }
    Serial.println("COMP FLASH: Loaded 5-object competition table from ESP32 NVS.");
  } else {
    g_compPrefs.end();
    return false;
  }
  g_compPrefs.end();
  _rev++;
  return true;
}

void CompetitionManager::printStatus() const {
  Serial.printf("=== COMPETITION 5-OBJECT TABLE (Z_Clear=%.1fmm, SoftLand=%.1fmm, GripOpen=%.0f) ===\r\n",
                _zClearance, _preLandMm, _gripper.getOpenAngle());
  for (uint8_t i = 0; i < COMP_NUM_OBJECTS; i++) {
    const CompSlot& s = _slots[i];
    Serial.printf("  #%u %-5s [%s|%s] | PICK(%c): %6.1f,%6.1f,%5.1f | PLACE(%c): %6.1f,%6.1f,%5.1f | Grip:%3u deg\r\n",
                  i + 1, OBJ_NAMES[i],
                  s.enabled ? "ON " : "OFF",
                  s.delicate ? "SOFT" : "FAST",
                  s.pickSet ? '*' : '-', s.pickPos.x, s.pickPos.y, s.pickPos.z,
                  s.placeSet ? '*' : '-', s.placePos.x, s.placePos.y, s.placePos.z,
                  s.gripCloseDeg);
  }
}
