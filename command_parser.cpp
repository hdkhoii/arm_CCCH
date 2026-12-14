#include "command_parser.h"
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

CommandParser::CommandParser(MotionController& motion, RobotStateMachine& fsm, StepperManager& steppers, EndstopManager& endstops)
  : _motion(motion),
    _fsm(fsm),
    _steppers(steppers),
    _endstops(endstops),
    _gripper(nullptr),
    _comp(nullptr),
    _lineIdx(0),
    _lastFeedMms(DEFAULT_FEEDRATE_MMS),
    _lastJointSpeedDps(DEFAULT_JOINT_SPEED_DPS),
    _telemetryIntervalMs(0),
    _lastTelemetryMs(0) {}

void CommandParser::begin() {
  _lineIdx = 0;
  _telemetryIntervalMs = 0;
}

void CommandParser::update() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    // Instant real-time E-Stop character '!' (works even without pressing Enter)
    if (c == '!') {
      if (_comp) _comp->stop();
      _fsm.triggerEStop();
      _lineIdx = 0;
      continue;
    }

    if (c == '\r' || c == '\n') {
      if (_lineIdx > 0) {
        _lineBuf[_lineIdx] = '\0';
        processLine(_lineBuf);
        _lineIdx = 0;
      }
    } else if (_lineIdx < (sizeof(_lineBuf) - 1)) {
      _lineBuf[_lineIdx++] = c;
    }
  }

  // Optional real-time telemetry streaming (M154 S<ms>)
  if (_telemetryIntervalMs > 0) {
    uint32_t nowMs = millis();
    if ((nowMs - _lastTelemetryMs) >= _telemetryIntervalMs) {
      _lastTelemetryMs = nowMs;
      Serial.printf("[%s] ", _fsm.getStateName());
      _motion.printStatusReport();
    }
  }
}

bool CommandParser::parseFloatParam(const char* line, char key, float& outVal) const {
  const char* p = line;
  char upKey = toupper(key);
  while (*p) {
    if (toupper(*p) == upKey) {
      // Ensure it's a parameter token (start or preceded by space/digit)
      char next = *(p + 1);
      if (next == '-' || next == '+' || next == '.' || isdigit((unsigned char)next)) {
        outVal = strtof(p + 1, nullptr);
        return true;
      }
    }
    p++;
  }
  return false;
}

bool CommandParser::parseIntParam(const char* line, char key, int32_t& outVal) const {
  float f = 0.0f;
  if (!parseFloatParam(line, key, f)) return false;
  outVal = lroundf(f);
  return true;
}

void CommandParser::executeLine(const char* rawLine) {
  if (!rawLine) return;
  char buf[128];
  strncpy(buf, rawLine, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';
  if (buf[0] == '!' && (buf[1] == '\0' || isspace((unsigned char)buf[1]))) {
    if (_comp) _comp->stop();
    _fsm.triggerEStop();
    return;
  }
  processLine(buf);
}

void CommandParser::processLine(char* line) {
  // Trim leading spaces
  while (*line && isspace((unsigned char)*line)) line++;
  if (*line == '\0' || *line == ';') return;

  // Uppercase copy for keyword matching
  char upper[128];
  size_t i = 0;
  for (; line[i] && i < sizeof(upper) - 1; i++) {
    upper[i] = toupper((unsigned char)line[i]);
  }
  upper[i] = '\0';

  if (strncmp(upper, "HELP", 4) == 0 || strcmp(upper, "?") == 0) {
    printHelp();
  } else if (strncmp(upper, "ESTOP", 5) == 0) {
    if (_comp) _comp->stop();
    _fsm.triggerEStop();
  } else if (strncmp(upper, "RESET", 5) == 0) {
    _fsm.resetEStop();
  } else if (strncmp(upper, "JOG", 3) == 0) {
    handleJog(upper);
  } else if (strncmp(upper, "MODE", 4) == 0) {
    handleMode(upper);
  } else if (strncmp(upper, "TEACH", 5) == 0) {
    handleTeach(upper);
  } else if (strncmp(upper, "AUTO", 4) == 0) {
    handleAuto(upper);
  } else if (strncmp(upper, "WRIST", 5) == 0 && (!upper[5] || isspace(upper[5]))) {
    const char* arg = upper + 5;
    while (isspace(*arg)) ++arg;
    if (!_gripper || _gripper->getWristAngle() < 0) {
      Serial.println("WRIST ERR: PWM unavailable");
      return;
    }
    if (*arg) {
      char* end;
      long deg = strtol(arg, &end, 10);
      while (isspace(*end)) ++end;
      if (*end || deg < 0 || deg > 180) {
        Serial.println("ERR: WRIST <0..180> (integer)");
        return;
      }
      if (_fsm.isEStop() || !_gripper->setWristAngle(deg)) {
        Serial.println("WRIST ERR: Check ESTOP or PWM");
        return;
      }
    }
    Serial.printf("WRIST: %d deg (X+)\r\n", _gripper->getWristAngle());
  } else if (strncmp(upper, "GRIP", 4) == 0) {
    handleGrip(upper);
  } else if (strncmp(upper, "COMP", 4) == 0) {
    handleComp(upper);
  } else if (upper[0] == 'G') {
    handleGCode(upper);
  } else if (upper[0] == 'M') {
    handleMCode(upper);
  } else if (upper[0] == 'J') {
    handleJCode(upper);
  } else {
    Serial.printf("ERR: Unknown command '%s'. Type HELP for command list.\r\n", upper);
  }
}

void CommandParser::handleGCode(const char* line) {
  int32_t code = -1;
  if (!parseIntParam(line, 'G', code)) return;

  if (_fsm.isEStop()) {
    Serial.println("ERR: ESTOP active. Send M999 or RESET first.");
    return;
  }

  switch (code) {
    case 0:
    case 1: {
      // Linear Cartesian Move: G0/G1 X.. Y.. Z.. F..
      _steppers.enable();
      CartesianPos base = _motion.getPlannedMachineCartesian();
      CartesianPos off  = _motion.getWorkOffset();
      CartesianPos target = base;

      float v = 0.0f;
      if (_motion.isRelativeMode()) {
        if (parseFloatParam(line, 'X', v)) target.x += v;
        if (parseFloatParam(line, 'Y', v)) target.y += v;
        if (parseFloatParam(line, 'Z', v)) target.z += v;
      } else {
        if (parseFloatParam(line, 'X', v)) target.x = v + off.x;
        if (parseFloatParam(line, 'Y', v)) target.y = v + off.y;
        if (parseFloatParam(line, 'Z', v)) target.z = v + off.z;
      }
      if (parseFloatParam(line, 'F', v)) _lastFeedMms = v;

      KinError err = _motion.enqueueLinear(target, _lastFeedMms);
      if (err == KinError::OK) {
        Serial.println("OK");
      } else {
        Serial.printf("ERR: Move rejected (%s)\r\n", Kinematics::errorToString(err));
      }
      break;
    }

    case 2:
    case 3: {
      // Circular Arc Interpolation in XY plane: G2 (CW) / G3 (CCW) X.. Y.. [Z..] I.. J.. [F..]
      _steppers.enable();
      CartesianPos base = _motion.getPlannedMachineCartesian();
      CartesianPos off  = _motion.getWorkOffset();
      CartesianPos target = base;

      float v = 0.0f, offI = 0.0f, offJ = 0.0f;
      if (_motion.isRelativeMode()) {
        if (parseFloatParam(line, 'X', v)) target.x += v;
        if (parseFloatParam(line, 'Y', v)) target.y += v;
        if (parseFloatParam(line, 'Z', v)) target.z += v;
      } else {
        if (parseFloatParam(line, 'X', v)) target.x = v + off.x;
        if (parseFloatParam(line, 'Y', v)) target.y = v + off.y;
        if (parseFloatParam(line, 'Z', v)) target.z = v + off.z;
      }
      parseFloatParam(line, 'I', offI);
      parseFloatParam(line, 'J', offJ);
      if (parseFloatParam(line, 'F', v)) _lastFeedMms = v;

      KinError err = _motion.enqueueArcXY(target, offI, offJ, (code == 2), _lastFeedMms);
      if (err == KinError::OK) {
        Serial.println("OK ARC");
      } else {
        Serial.printf("ERR: Arc rejected (%s)\r\n", Kinematics::errorToString(err));
      }
      break;
    }

    case 4: {
      // Dwell: G4 S<sec> or G4 P<ms>
      float sec = 0.0f, ms = 0.0f;
      uint32_t dwellMs = 0;
      if (parseFloatParam(line, 'P', ms)) dwellMs = (uint32_t)ms;
      else if (parseFloatParam(line, 'S', sec)) dwellMs = (uint32_t)(sec * 1000.0f);
      _motion.enqueueDwell(dwellMs);
      Serial.println("OK");
      break;
    }

    case 28:
      // Two-stage precision homing
      _fsm.requestHoming();
      break;

    case 90:
      _motion.setRelativeMode(false);
      Serial.println("OK: Absolute mode (G90)");
      break;

    case 91:
      _motion.setRelativeMode(true);
      Serial.println("OK: Relative mode (G91)");
      break;

    case 92: {
      // Set work coordinate offset (G92 X.. Y.. Z.. or G92 alone to reset offsets)
      float vx, vy, vz;
      bool hasX = parseFloatParam(line, 'X', vx);
      bool hasY = parseFloatParam(line, 'Y', vy);
      bool hasZ = parseFloatParam(line, 'Z', vz);
      if (!hasX && !hasY && !hasZ) {
        _motion.resetWorkOffset();
        Serial.println("OK: Work offsets reset.");
      } else {
        CartesianPos cur = _motion.getCurrentMachineCartesian();
        CartesianPos off = _motion.getWorkOffset();
        if (hasX) off.x = cur.x - vx;
        if (hasY) off.y = cur.y - vy;
        if (hasZ) off.z = cur.z - vz;
        _motion.setWorkOffset(off);
        Serial.println("OK: Work offset updated.");
      }
      break;
    }

    default:
      Serial.printf("ERR: Unsupported G%ld\r\n", (long)code);
      break;
  }
}

void CommandParser::handleJCode(const char* line) {
  // Joint-space synchronized PTP move: J0 A<J1_deg> B<J2_deg> C<J3_deg> F<deg/s>
  int32_t code = -1;
  if (!parseIntParam(line, 'J', code) || code != 0) {
    Serial.println("ERR: Use J0 A<base_deg> B<shoulder_deg> C<elbow_deg> [F<deg/s>]");
    return;
  }
  if (_fsm.isEStop()) {
    Serial.println("ERR: ESTOP active.");
    return;
  }

  _steppers.enable();
  JointAngles target = _motion.getPlannedJoints();
  float v = 0.0f;
  if (_motion.isRelativeMode()) {
    if (parseFloatParam(line, 'A', v)) target.j1 += v;
    if (parseFloatParam(line, 'B', v)) target.j2 += v;
    if (parseFloatParam(line, 'C', v)) target.j3 += v;
  } else {
    if (parseFloatParam(line, 'A', v)) target.j1 = v;
    if (parseFloatParam(line, 'B', v)) target.j2 = v;
    if (parseFloatParam(line, 'C', v)) target.j3 = v;
  }
  if (parseFloatParam(line, 'F', v)) _lastJointSpeedDps = v;

  KinError err = _motion.enqueueJointPTP(target, _lastJointSpeedDps);
  if (err == KinError::OK) {
    Serial.println("OK JOINT");
  } else {
    Serial.printf("ERR: Joint move rejected (%s)\r\n", Kinematics::errorToString(err));
  }
}

void CommandParser::handleMCode(const char* line) {
  int32_t code = -1;
  if (!parseIntParam(line, 'M', code)) return;

  switch (code) {
    case 3:
    case 5: {
      // Servo Gripper Control: M3 [S<deg>] [R<dps>] = Close, M5 [S<deg>] [R<dps>] = Open
      float targetDeg = (code == 3)
                          ? (_gripper ? _gripper->getCloseAngle() : GRIPPER_CLOSE_DEG)
                          : (_gripper ? _gripper->getOpenAngle() : GRIPPER_OPEN_DEG);
      float rampDps = GRIPPER_DEFAULT_RAMP_DPS;
      parseFloatParam(line, 'S', targetDeg);
      parseFloatParam(line, 'R', rampDps);
      _motion.enqueueGripperServo(targetDeg, rampDps);
      Serial.printf("OK: M%ld Gripper -> %.0f deg (ramp %.0f deg/s)\r\n", (long)code, targetDeg, rampDps);
      break;
    }

    case 17:
      _steppers.enable();
      _motion.syncPlannerToCurrentSteps();
      Serial.println("OK: Steppers ENABLED");
      break;

    case 18:
      _motion.clearQueue();
      _steppers.disable();
      Serial.println("OK: Steppers DISABLED");
      break;

    case 112:
      if (_comp) _comp->stop();
      _fsm.triggerEStop();
      break;

    case 114:
      Serial.printf("[%s] ", _fsm.getStateName());
      _motion.printStatusReport();
      break;

    case 119:
      _endstops.printReport();
      break;

    case 154: {
      // Auto telemetry stream: M154 S<ms> (0 = off)
      int32_t ms = 0;
      parseIntParam(line, 'S', ms);
      _telemetryIntervalMs = (ms > 0 && ms < 50) ? 50 : (uint32_t)(ms > 0 ? ms : 0);
      Serial.printf("OK: Telemetry stream %s (%lums)\r\n", _telemetryIntervalMs ? "ON" : "OFF", (unsigned long)_telemetryIntervalMs);
      break;
    }

    case 205: {
      // Speed profile: M205 S<0:FLAT | 1:TRAP | 2:COSINE | 3:S-CURVE_QUINTIC>
      int32_t s = 3;
      if (parseIntParam(line, 'S', s) && s >= 0 && s <= 3) {
        _motion.setSpeedProfile((SpeedProfile)s);
        const char* names[] = { "FLAT", "TRAPEZOIDAL", "COSINE", "SCURVE_QUINTIC" };
        Serial.printf("OK: Speed profile = %s\r\n", names[s]);
      } else {
        Serial.println("ERR: Use M205 S0..S3 (0=Flat, 1=Trap, 2=Cosine, 3=S-Curve)");
      }
      break;
    }

    case 220: {
      // Real-time Speed Override: M220 S<10..200>
      int32_t pct = 100;
      if (parseIntParam(line, 'S', pct)) {
        _motion.setSpeedOverride((uint16_t)pct);
        Serial.printf("OK: Speed override = %u%%\r\n", _motion.getSpeedOverride());
      }
      break;
    }

    case 999:
      _fsm.resetEStop();
      break;

    default:
      Serial.printf("ERR: Unsupported M%ld\r\n", (long)code);
      break;
  }
}

void CommandParser::handleJog(const char* line) {
  // Syntax: JOG X 10 [F40]  |  JOG Y -5  |  JOG J1 15 [F30]  |  JOG J2 -5
  char axisTok[8] = {0};
  float delta = 0.0f;
  float speed = 0.0f;
  bool hasSpeed = parseFloatParam(line, 'F', speed);

  int parsed = sscanf(line, "JOG %7s %f", axisTok, &delta);
  if (parsed < 2) {
    Serial.println("ERR: Usage: JOG <X|Y|Z|J1|J2|J3> <delta> [F<speed>]");
    return;
  }

  KinError err = KinError::OK;
  if (axisTok[0] == 'J' && (axisTok[1] >= '1' && axisTok[1] <= '3')) {
    uint8_t jIdx = axisTok[1] - '0';
    err = _fsm.jogJoint(jIdx, delta, hasSpeed ? speed : DEFAULT_JOG_SPEED_DPS);
  } else if (axisTok[0] == 'X' || axisTok[0] == 'Y' || axisTok[0] == 'Z') {
    err = _fsm.jogCartesian(axisTok[0], delta, hasSpeed ? speed : DEFAULT_JOG_SPEED_MMS);
  } else {
    Serial.println("ERR: Axis must be X, Y, Z, J1, J2, or J3.");
    return;
  }

  if (err == KinError::OK) {
    Serial.println("OK JOG");
  } else {
    Serial.printf("ERR: Jog rejected (%s)\r\n", Kinematics::errorToString(err));
  }
}

void CommandParser::handleMode(const char* line) {
  if (strstr(line, "MANUAL")) _fsm.setMode(SystemState::MANUAL);
  else if (strstr(line, "TEACH")) _fsm.setMode(SystemState::TEACH);
  else if (strstr(line, "IDLE")) _fsm.setMode(SystemState::IDLE);
  else Serial.printf("MODE: Current = %s (use MODE IDLE|MANUAL|TEACH)\r\n", _fsm.getStateName());
}

void CommandParser::handleTeach(const char* line) {
  if (strstr(line, "ADD")) {
    bool isJoint = (strstr(line, "JOINT") != nullptr);
    float spd = isJoint ? _lastJointSpeedDps : _lastFeedMms;
    float fVal = 0.0f;
    int32_t dVal = 300;
    int32_t gVal = -1;
    if (parseFloatParam(line, 'F', fVal)) spd = fVal;
    parseIntParam(line, 'D', dVal);
    parseIntParam(line, 'G', gVal);
    _fsm.teachAddCurrent(isJoint, spd, (uint32_t)(dVal > 0 ? dVal : 0), (int8_t)gVal);
  } else if (strstr(line, "LIST")) {
    _fsm.teachList();
  } else if (strstr(line, "DEL")) {
    int idx = -1;
    const char* p = strstr(line, "DEL") + 3;
    while (*p && isspace((unsigned char)*p)) p++;
    if (*p && (isdigit((unsigned char)*p) || *p == '-')) idx = atoi(p);
    _fsm.teachDelete(idx);
  } else if (strstr(line, "CLEAR")) {
    _fsm.teachClear();
  } else if (strstr(line, "SAVE")) {
    _fsm.saveToFlash();
  } else if (strstr(line, "LOAD")) {
    _fsm.loadFromFlash();
  } else {
    Serial.println("TEACH commands: TEACH ADD [JOINT] [F<spd>] [D<ms>] | LIST | DEL [idx] | CLEAR | SAVE | LOAD");
  }
}

void CommandParser::handleAuto(const char* line) {
  if (strstr(line, "LOOP")) _fsm.autoStart(true);
  else if (strstr(line, "RUN")) _fsm.autoStart(false);
  else if (strstr(line, "PAUSE")) _fsm.autoPause();
  else if (strstr(line, "RESUME")) _fsm.autoResume();
  else if (strstr(line, "STOP")) _fsm.autoStop();
  else Serial.println("AUTO commands: AUTO RUN | AUTO LOOP | AUTO PAUSE | AUTO RESUME | AUTO STOP");
}

void CommandParser::handleGrip(const char* line) {
  if (!_gripper) {
    Serial.println("ERR: Gripper servo not attached.");
    return;
  }
  if (strstr(line, "CAL OPEN")) {
    float deg = _gripper->getOpenAngle();
    if (sscanf(line, "GRIP CAL OPEN %f", &deg) == 1) {
      _gripper->setOpenAngle(deg);
      _gripper->open(0);
      Serial.printf("GRIP: Open angle calibrated to %.0f deg\r\n", deg);
    }
  } else if (strstr(line, "CAL CLOSE")) {
    float deg = _gripper->getCloseAngle();
    if (sscanf(line, "GRIP CAL CLOSE %f", &deg) == 1) {
      _gripper->setCloseAngle(deg);
      _gripper->close(0);
      Serial.printf("GRIP: Close angle calibrated to %.0f deg\r\n", deg);
    }
  } else if (strstr(line, "OPEN")) {
    _gripper->open();
    Serial.printf("GRIP: Open (%.0f deg)\r\n", _gripper->getOpenAngle());
  } else if (strstr(line, "CLOSE")) {
    _gripper->close();
    Serial.printf("GRIP: Close (%.0f deg)\r\n", _gripper->getCloseAngle());
  } else if (strstr(line, "SAVE")) {
    _gripper->saveCalibration();
  } else {
    float deg = 0.0f;
    if (sscanf(line, "GRIP %f", &deg) == 1) {
      _gripper->setAngle(deg, GRIPPER_DEFAULT_RAMP_DPS);
      Serial.printf("GRIP: Set angle -> %.0f deg\r\n", deg);
    } else {
      Serial.printf("GRIP: Cur=%.0f | Open=%.0f | Close=%.0f (Use: GRIP <deg> | OPEN | CLOSE | CAL OPEN/CLOSE <deg> | SAVE)\r\n",
                    _gripper->getCurrentAngle(), _gripper->getOpenAngle(), _gripper->getCloseAngle());
    }
  }
}

void CommandParser::handleComp(const char* line) {
  if (!_comp) {
    Serial.println("ERR: Competition engine not attached.");
    return;
  }
  if (_fsm.isEStop() && !strstr(line, "LIST") && !strstr(line, "CHECK") && !strstr(line, "SAVE")) {
    Serial.println("ERR: ESTOP active. Send M999 first.");
    return;
  }

  int idx = 0;
  int val = 0;
  float fval = 0.0f;
  char sub[16] = {0};

  if (strstr(line, "LIST")) {
    _comp->printStatus();
  } else if (strstr(line, "INTERP")) {
    _comp->interpolateTrayLine();
  } else if (strstr(line, "CHECK")) {
    _comp->validateAll(true);
  } else if (strstr(line, "RUN ALL")) {
    _comp->startRunAll();
  } else if (sscanf(line, "COMP RUN %d", &idx) == 1) {
    if (idx >= 1 && idx <= COMP_NUM_OBJECTS) _comp->startRunSingle((uint8_t)(idx - 1));
    else Serial.println("ERR: Object index must be 1..5");
  } else if (strstr(line, "PAUSE")) {
    _comp->pause();
  } else if (strstr(line, "RESUME")) {
    _comp->resume();
  } else if (strstr(line, "STOP")) {
    _comp->stop();
  } else if (strstr(line, "SAVE")) {
    _comp->saveToFlash();
  } else if (strstr(line, "LOAD")) {
    _comp->loadFromFlash();
  } else if (strstr(line, "RESET")) {
    _comp->resetDefaults();
    Serial.println("COMP: Reset defaults in RAM (send COMP SAVE to persist).");
  } else if (sscanf(line, "COMP SET %d %15s", &idx, sub) == 2) {
    if (idx < 1 || idx > COMP_NUM_OBJECTS) { Serial.println("ERR: Index 1..5"); return; }
    if (strcmp(sub, "PICK") == 0) _comp->setPickCurrent((uint8_t)(idx - 1));
    else if (strcmp(sub, "PLACE") == 0) _comp->setPlaceCurrent((uint8_t)(idx - 1));
    else Serial.println("ERR: Use COMP SET <1..5> PICK|PLACE");
  } else if (sscanf(line, "COMP GO %d %15s", &idx, sub) == 2) {
    if (idx < 1 || idx > COMP_NUM_OBJECTS) { Serial.println("ERR: Index 1..5"); return; }
    KinError err = KinError::UNREACHABLE_GEOMETRY;
    if (strcmp(sub, "PICK") == 0) err = _comp->goToPickSafe((uint8_t)(idx - 1));
    else if (strcmp(sub, "PLACE") == 0) err = _comp->goToPlaceSafe((uint8_t)(idx - 1));
    if (err != KinError::OK) Serial.printf("ERR: Move rejected (%s)\r\n", Kinematics::errorToString(err));
  } else if (sscanf(line, "COMP GRIP %d %d", &idx, &val) == 2) {
    if (idx >= 1 && idx <= COMP_NUM_OBJECTS) _comp->setSlotGripClose((uint8_t)(idx - 1), (uint8_t)val);
  } else if (sscanf(line, "COMP EN %d %d", &idx, &val) == 2) {
    if (idx >= 1 && idx <= COMP_NUM_OBJECTS) _comp->setSlotEnabled((uint8_t)(idx - 1), val != 0);
  } else if (sscanf(line, "COMP SOFT %d %d", &idx, &val) == 2) {
    if (idx >= 1 && idx <= COMP_NUM_OBJECTS) _comp->setSlotDelicate((uint8_t)(idx - 1), val != 0);
  } else if (sscanf(line, "COMP CLEARANCE %f", &fval) == 1) {
    _comp->setZClearance(fval);
  } else if (sscanf(line, "COMP PRELAND %f", &fval) == 1) {
    _comp->setPreLandMm(fval);
  } else {
    Serial.println("COMP commands: LIST | SET <1..5> PICK/PLACE | GO <1..5> PICK/PLACE | GRIP <1..5> <deg>");
    Serial.println("               INTERP | CHECK | RUN ALL | RUN <1..5> | PAUSE | RESUME | STOP | SAVE | LOAD");
  }
}

void CommandParser::printHelp() const {
  Serial.println(F("\r\n================ 4-DOF ARM CONTROLLER (ESP32 PRO) ================"));
  Serial.println(F(" [HOMING & STATUS]"));
  Serial.println(F("   G28                     : Home Y -> X -> Z (X: SpnEn/D12, Z: SpnDir/D13)"));
  Serial.println(F("   M114                    : Read real-time (X,Y,Z) & Joint Angles (J1,J2,J3)"));
  Serial.println(F("   M154 S<ms>              : Stream live angles/pose every <ms> (S0=off)"));
  Serial.println(F("   M119                    : Check X/Y/Z endstop states"));
  Serial.println(F(" [MOTION CONTROL]"));
  Serial.println(F("   G0/G1 X.. Y.. Z.. F..   : Linear Cartesian move (S-curve IK)"));
  Serial.println(F("   G2/G3 X.. Y.. I.. J.. F : Circular Arc CW/CCW in XY plane"));
  Serial.println(F("   J0 A.. B.. C.. F..      : Synchronized Joint PTP (A=Base,B=Shldr,C=Elbow)"));
  Serial.println(F("   G4 S<sec> / P<ms>       : Non-blocking dwell"));
  Serial.println(F("   G90 / G91 / G92         : Absolute / Relative / Set Work Offset"));
  Serial.println(F("   M205 S<0..3>            : Profile 0=Flat 1=Trap 2=Cosine 3=S-Curve(Quintic)"));
  Serial.println(F("   M220 S<10..200>         : Real-time speed override (%)"));
  Serial.println(F("   M17 / M18               : Enable / Disable steppers"));
  Serial.println(F(" [MANUAL & TEACH / AUTO]"));
  Serial.println(F("   MODE IDLE|MANUAL|TEACH  : Switch operating mode"));
  Serial.println(F("   JOG <X|Y|Z|J1|J2|J3> <d>: Jog axis/joint safely within limits"));
  Serial.println(F("   TEACH ADD [JOINT] F.. D.: Record current pose (optional dwell D in ms)"));
  Serial.println(F("   TEACH LIST|DEL|CLEAR    : Manage recorded waypoints"));
  Serial.println(F("   TEACH SAVE | TEACH LOAD : Persist program in ESP32 Flash (NVS)"));
  Serial.println(F("   AUTO RUN | AUTO LOOP    : Execute taught program (1 cycle / loop)"));
  Serial.println(F("   AUTO PAUSE|RESUME|STOP  : Control running Auto program"));
  Serial.println(F(" [GRIPPER SERVO (GPIO 23 / Z+)]"));
  Serial.println(F("   WRIST [0..180]          : Read/set rotation (X+ / GPIO13, center 90)"));
  Serial.println(F("   M3 [S<deg>] [R<dps>]    : Close gripper (optional angle & smooth ramp)"));
  Serial.println(F("   M5 [S<deg>] [R<dps>]    : Open gripper"));
  Serial.println(F("   GRIP <deg>|OPEN|CLOSE   : Direct manual servo control"));
  Serial.println(F("   GRIP CAL OPEN|CLOSE <d> : Calibrate default Open/Close angles"));
  Serial.println(F(" [COMPETITION 5-OBJECT PICK & PLACE]"));
  Serial.println(F("   COMP LIST               : Show 5 objects (1:ROUND 2:CUBE 3:HEX 4:PRISM 5:EGG)"));
  Serial.println(F("   COMP SET <1..5> PICK|PLACE : Record current pose as Pick/Place"));
  Serial.println(F("   COMP GO  <1..5> PICK|PLACE : Safe-Z move to verify Pick/Place"));
  Serial.println(F("   COMP INTERP             : Auto-interpolate Place #2..#4 from #1 & #5"));
  Serial.println(F("   COMP GRIP <1..5> <deg>  : Set per-object grip close angle"));
  Serial.println(F("   COMP CHECK              : Pre-flight IK check for all 5 objects"));
  Serial.println(F("   COMP RUN ALL | RUN <n>  : Execute Auto Safe-Z Soft-Land Pick & Place"));
  Serial.println(F("   COMP SAVE | LOAD        : Persist 5-object table to ESP32 Flash"));
  Serial.println(F(" [SAFETY]"));
  Serial.println(F("   !  or  M112  or  ESTOP  : Instant Emergency Stop"));
  Serial.println(F("   M999 or RESET           : Clear ESTOP state"));
  Serial.println(F("==================================================================\r\n"));
}
