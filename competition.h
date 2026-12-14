#pragma once
#include <Arduino.h>
#include "config.h"
#include "motion.h"
#include "gripper_servo.h"

// ============================================================================
//  COMPETITION 5-OBJECT PICK-AND-PLACE ENGINE
//  Objects (matching 5-slot linear tray):
//    1: ROUND  (Khoi tron / tru)   - Delicate S-Curve + gentle servo close
//    2: CUBE   (Lap phuong)        - Fast crisp cycle
//    3: HEX    (Luc giac)          - Fast crisp cycle
//    4: PRISM  (Lang tru tam giac) - Fast crisp cycle
//    5: EGG    (Qua trung)         - Delicate S-Curve + ultra-soft landing
// ============================================================================

struct CompSlot {
  CartesianPos pickPos;
  CartesianPos placePos;
  bool pickSet;
  bool placeSet;
  bool enabled;
  bool delicate;
  uint8_t gripCloseDeg;
  uint8_t gripOpenDeg;
  float travelSpeed;      // mm/s
  float approachSpeed;    // mm/s (final Soft-Landing speed)
  uint16_t gripDwellMs;   // settle time after servo open/close
};

enum class CompRunState : uint8_t {
  IDLE = 0,
  RUNNING,
  PAUSED,
  DONE,
  ERROR
};

enum class CompPhase : uint8_t {
  PH_IDLE = 0,
  PH_OPEN_PRE,
  PH_APPROACH_PICK,
  PH_PRELAND_PICK,
  PH_DESCEND_PICK,
  PH_GRIP_CLOSE,
  PH_RETRACT_PICK,
  PH_APPROACH_PLACE,
  PH_PRELAND_PLACE,
  PH_DESCEND_PLACE,
  PH_GRIP_OPEN,
  PH_RETRACT_PLACE,
  PH_RETURN_HOME
};

class CompetitionManager {
public:
  CompetitionManager(MotionController& motion, StepperManager& steppers, GripperServo& gripper);

  void begin();
  void update(); // Call in loop()

  // Calibration & Manual Teaching (idx0 = 0..4)
  bool setPickCurrent(uint8_t idx0);
  bool setPlaceCurrent(uint8_t idx0);
  bool setSlotGripClose(uint8_t idx0, uint8_t deg);
  bool setSlotEnabled(uint8_t idx0, bool en);
  bool setSlotDelicate(uint8_t idx0, bool delicate);

  // Safe-Z guided manual verification moves
  KinError goToPickSafe(uint8_t idx0);
  KinError goToPlaceSafe(uint8_t idx0);

  // Linear 3D tray interpolation: uses Slot 1 & Slot 5 Place to auto-fill Slots 2, 3, 4
  bool interpolateTrayLine();

  // Global parameters
  void setZClearance(float mm);
  void setPreLandMm(float mm);
  void setReturnHomeAfter(bool en) { _returnHomeAfter = en; _rev++; }
  float getZClearance() const { return _zClearance; }
  float getPreLandMm() const { return _preLandMm; }
  bool getReturnHomeAfter() const { return _returnHomeAfter; }

  // Pre-flight trajectory check (validates every phase of enabled slots)
  bool validateSlot(uint8_t idx0, bool printReport = false) const;
  bool validateAll(bool printReport = true) const;

  // Execution control
  bool startRunAll();
  bool startRunSingle(uint8_t idx0);
  void pause();
  void resume();
  void stop();

  // Persistence
  bool saveToFlash();
  bool loadFromFlash();
  void resetDefaults();
  void printStatus() const;

  // Queries for Web HMI & Telemetry
  static const char* getObjectName(uint8_t idx0);
  const char* getPhaseName() const;
  const char* getRunStateName() const;
  CompRunState getRunState() const { return _runState; }
  bool isRunning() const { return _runState == CompRunState::RUNNING || _runState == CompRunState::PAUSED; }
  uint8_t getActiveSlotIndex() const { return _activeSlot; }
  uint8_t getCompletedCount() const { return _completedCount; }
  uint8_t getTotalRunCount() const { return _totalRunCount; }
  uint32_t getElapsedMs() const;
  uint32_t getRevision() const { return _rev; }
  const CompSlot& getSlot(uint8_t idx0) const { return _slots[idx0 < COMP_NUM_OBJECTS ? idx0 : 0]; }

private:
  MotionController& _motion;
  StepperManager& _steppers;
  GripperServo& _gripper;

  CompSlot _slots[COMP_NUM_OBJECTS];
  float _zClearance;
  float _preLandMm;
  bool _returnHomeAfter;
  uint32_t _rev;

  // Runtime state machine
  CompRunState _runState;
  CompPhase _phase;
  bool _singleMode;
  uint8_t _activeSlot;
  uint8_t _completedCount;
  uint8_t _totalRunCount;
  uint32_t _runStartMs;
  uint32_t _runEndMs;

  float computeSafeZ(const CompSlot& s) const;
  bool advanceToNextEnabledSlot();
  KinError executeSafeMoveTo(const CartesianPos& dest, float travelSpd, float approachSpd);
};
