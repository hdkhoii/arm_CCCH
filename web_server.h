#pragma once
#include <Arduino.h>
#include "config.h"
#include "motion.h"
#include "teach_auto.h"
#include "endstop.h"
#include "command_parser.h"
#include "gripper_servo.h"
#include "competition.h"

#if ENABLE_WEB_UI

struct TelemetrySnapshot {
  float x, y, z;
  float j1, j2, j3;
  int32_t sx, sy, sz;
  bool homed;
  bool ex, ey, ez;
  uint8_t qCount;
  uint8_t profile;
  uint16_t overridePct;
  uint32_t autoCycles;
  char stateName[16];
  // Gripper & Competition telemetry
  float gripCur, gripOpen, gripClose;
  int wristDeg;
  char compState[12];
  char compPhase[20];
  uint8_t compSlot;
  uint8_t compDone;
  uint8_t compTotal;
  uint32_t compMs;
};

struct CompSnapshot {
  CompSlot slots[COMP_NUM_OBJECTS];
  bool slotValid[COMP_NUM_OBJECTS];
  float zClearance;
  float preLandMm;
};

class WebHMIServer {
public:
  WebHMIServer();

  // Starts Wi-Fi AP and launches HTTP server task pinned to ESP32 Core 0
  void begin();

  // Called on Core 1 in loop():
  // 1) Executes any commands queued from Web UI via CommandParser
  // 2) Refreshes thread-safe telemetry, waypoint & competition snapshots (~20 Hz)
  void syncFromControlCore(MotionController& motion,
                           RobotStateMachine& fsm,
                           EndstopManager& endstops,
                           CommandParser& parser,
                           GripperServo& gripper,
                           CompetitionManager& comp);

private:
  static void serverTaskEntry(void* pvParam);
  void runServerLoop();

  QueueHandle_t _cmdQueue;
  portMUX_TYPE _snapMux;
  SemaphoreHandle_t _wpMutex;

  TelemetrySnapshot _snap;
  Waypoint _wpCache[MAX_WAYPOINTS];
  uint8_t _wpCacheCount;
  uint32_t _wpCacheRev;

  CompSnapshot _compCache;
  uint32_t _compCacheRev;
  uint32_t _lastSnapMs;
};

#endif // ENABLE_WEB_UI
