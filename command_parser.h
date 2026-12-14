#pragma once
#include <Arduino.h>
#include "motion.h"
#include "teach_auto.h"
#include "endstop.h"
#include "gripper_servo.h"
#include "competition.h"

class CommandParser {
public:
  CommandParser(MotionController& motion, RobotStateMachine& fsm, StepperManager& steppers, EndstopManager& endstops);

  void attachGripper(GripperServo* gripper) { _gripper = gripper; }
  void attachCompetition(CompetitionManager* comp) { _comp = comp; }

  void begin();
  void update(); // Non-blocking serial line reader + optional telemetry stream
  void executeLine(const char* rawLine); // Thread-safe entry point (called from Core 1)
  void printHelp() const;

private:
  MotionController& _motion;
  RobotStateMachine& _fsm;
  StepperManager& _steppers;
  EndstopManager& _endstops;
  GripperServo* _gripper;
  CompetitionManager* _comp;

  char _lineBuf[128];
  uint8_t _lineIdx;
  float _lastFeedMms;
  float _lastJointSpeedDps;

  // Periodic real-time angle/pose telemetry (M154 S<ms>)
  uint32_t _telemetryIntervalMs;
  uint32_t _lastTelemetryMs;

  void processLine(char* line);
  bool parseFloatParam(const char* line, char key, float& outVal) const;
  bool parseIntParam(const char* line, char key, int32_t& outVal) const;

  void handleGCode(const char* line);
  void handleMCode(const char* line);
  void handleJCode(const char* line);
  void handleJog(const char* line);
  void handleMode(const char* line);
  void handleTeach(const char* line);
  void handleAuto(const char* line);
  void handleGrip(const char* line);
  void handleComp(const char* line);
};
