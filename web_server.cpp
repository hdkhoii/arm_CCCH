#include "web_server.h"
#include "pinout_wemosD1R32.h"

#if ENABLE_WEB_UI

#include <WiFi.h>
#include <WebServer.h>
#include <string.h>
#include <strings.h>
#include "web_ui.h"

struct WebCmdMsg {
  char text[120];
};

static WebServer* g_httpServer = nullptr;

// Shared lock-free buffer for real-time 3-axis keyboard teleop (Core 0 -> Core 1)
static portMUX_TYPE g_teleopMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool g_teleopPending = false;
static float g_teleopV1 = 0.0f, g_teleopV2 = 0.0f, g_teleopV3 = 0.0f;

WebHMIServer::WebHMIServer()
  : _cmdQueue(nullptr),
    _snapMux(portMUX_INITIALIZER_UNLOCKED),
    _wpMutex(nullptr),
    _wpCacheCount(0),
    _wpCacheRev(0xFFFFFFFFUL),
    _compCacheRev(0xFFFFFFFFUL),
    _lastSnapMs(0) {
  memset(&_snap, 0, sizeof(_snap));
  memset(&_compCache, 0, sizeof(_compCache));
  strcpy(_snap.stateName, "IDLE");
  strcpy(_snap.compState, "IDLE");
  strcpy(_snap.compPhase, "IDLE");
  _snap.overridePct = 100;
  _snap.profile = 3;
  _snap.gripCur = GRIPPER_OPEN_DEG;
  _snap.gripOpen = GRIPPER_OPEN_DEG;
  _snap.gripClose = GRIPPER_CLOSE_DEG;
  _snap.wristDeg = WRIST_CENTER_DEG;
}

void WebHMIServer::begin() {
  _cmdQueue = xQueueCreate(WEB_CMD_QUEUE_LEN, sizeof(WebCmdMsg));
  _wpMutex  = xSemaphoreCreateMutex();

  // Che do AP truc tiep cho do tre thap nhat khi lai ban phim
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD);
  IPAddress ip = WiFi.softAPIP();

  Serial.printf("WEB HMI (AP): Wi-Fi '%s' (pass: %s) ready at http://%s\r\n",
                WIFI_AP_SSID, WIFI_AP_PASSWORD, ip.toString().c_str());

  // Pin WebServer task to Core 0 so Core 1 stays 100% dedicated to real-time stepping & IK
  xTaskCreatePinnedToCore(
    serverTaskEntry,
    "WebHMI_Core0",
    6144,
    this,
    1,
    nullptr,
    0
  );
}

void WebHMIServer::serverTaskEntry(void* pvParam) {
  WebHMIServer* self = static_cast<WebHMIServer*>(pvParam);
  self->runServerLoop();
}

void WebHMIServer::runServerLoop() {
  g_httpServer = new WebServer(WEB_SERVER_PORT);

  // Serve embedded HTML HMI dashboard
  g_httpServer->on("/", HTTP_GET, []() {
    g_httpServer->send_P(200, "text/html", WEB_UI_HTML);
  });

  // Live telemetry JSON endpoint (lock-free quick copy via spinlock)
  g_httpServer->on("/api/status", HTTP_GET, [this]() {
    TelemetrySnapshot copy;
    portENTER_CRITICAL(&_snapMux);
    copy = _snap;
    portEXIT_CRITICAL(&_snapMux);

    char json[512];
    snprintf(json, sizeof(json),
             "{\"st\":\"%s\",\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,"
             "\"j1\":%.2f,\"j2\":%.2f,\"j3\":%.2f,"
             "\"sx\":%ld,\"sy\":%ld,\"sz\":%ld,"
             "\"homed\":%d,\"ex\":%d,\"ey\":%d,\"ez\":%d,"
             "\"q\":%u,\"prof\":%u,\"ovr\":%u,\"cyc\":%lu,"
             "\"gCur\":%.0f,\"gOpen\":%.0f,\"gClose\":%.0f,\"wrist\":%d,"
             "\"cSt\":\"%s\",\"cPh\":\"%s\",\"cIdx\":%u,\"cDone\":%u,\"cTot\":%u,\"cMs\":%lu}",
             copy.stateName,
             copy.x, copy.y, copy.z,
             copy.j1, copy.j2, copy.j3,
             (long)copy.sx, (long)copy.sy, (long)copy.sz,
             copy.homed ? 1 : 0,
             copy.ex ? 1 : 0, copy.ey ? 1 : 0, copy.ez ? 1 : 0,
             copy.qCount, copy.profile, copy.overridePct,
             (unsigned long)copy.autoCycles,
             copy.gripCur, copy.gripOpen, copy.gripClose, copy.wristDeg,
             copy.compState, copy.compPhase,
             copy.compSlot, copy.compDone, copy.compTotal,
             (unsigned long)copy.compMs);
    g_httpServer->send(200, "application/json", json);
  });

  // Competition 5-object table JSON endpoint
  g_httpServer->on("/api/comp", HTTP_GET, [this]() {
    String out;
    out.reserve(1536);
    if (xSemaphoreTake(_wpMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      char hdr[96];
      snprintf(hdr, sizeof(hdr), "{\"zClr\":%.1f,\"preL\":%.1f,\"slots\":[",
               _compCache.zClearance, _compCache.preLandMm);
      out = hdr;
      for (uint8_t i = 0; i < COMP_NUM_OBJECTS; i++) {
        const CompSlot& s = _compCache.slots[i];
        char item[240];
        snprintf(item, sizeof(item),
                 "%s{\"id\":%u,\"name\":\"%s\",\"en\":%d,\"soft\":%d,\"ok\":%d,"
                 "\"pSet\":%d,\"px\":%.1f,\"py\":%.1f,\"pz\":%.1f,"
                 "\"dSet\":%d,\"dx\":%.1f,\"dy\":%.1f,\"dz\":%.1f,\"g\":%u}",
                 (i > 0 ? "," : ""),
                 i + 1, CompetitionManager::getObjectName(i),
                 s.enabled ? 1 : 0, s.delicate ? 1 : 0,
                 _compCache.slotValid[i] ? 1 : 0,
                 s.pickSet ? 1 : 0, s.pickPos.x, s.pickPos.y, s.pickPos.z,
                 s.placeSet ? 1 : 0, s.placePos.x, s.placePos.y, s.placePos.z,
                 s.gripCloseDeg);
        out += item;
      }
      out += "]}";
      xSemaphoreGive(_wpMutex);
    } else {
      out = "{\"zClr\":45,\"preL\":14,\"slots\":[]}";
    }
    g_httpServer->send(200, "application/json", out);
  });

  // Waypoints table JSON endpoint
  g_httpServer->on("/api/waypoints", HTTP_GET, [this]() {
    String out;
    out.reserve(2048);
    out = "[";
    if (xSemaphoreTake(_wpMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      for (uint8_t i = 0; i < _wpCacheCount; i++) {
        const Waypoint& w = _wpCache[i];
        char item[160];
        snprintf(item, sizeof(item),
                 "%s{\"m\":\"%s\",\"x\":%.1f,\"y\":%.1f,\"z\":%.1f,"
                 "\"j1\":%.1f,\"j2\":%.1f,\"j3\":%.1f,\"f\":%.1f,\"d\":%lu}",
                 (i > 0 ? "," : ""),
                 w.isJointSpace ? "JNT" : "CRT",
                 w.cart.x, w.cart.y, w.cart.z,
                 w.joints.j1, w.joints.j2, w.joints.j3,
                 w.speed, (unsigned long)w.dwellMs);
        out += item;
      }
      xSemaphoreGive(_wpMutex);
    }
    out += "]";
    g_httpServer->send(200, "application/json", out);
  });

  // Command enqueue endpoint: POST /api/cmd?c=<gcode_or_cmd>
  g_httpServer->on("/api/cmd", HTTP_POST, [this]() {
    if (!g_httpServer->hasArg("c")) {
      g_httpServer->send(400, "text/plain", "Missing arg 'c'");
      return;
    }
    String cmd = g_httpServer->arg("c");
    cmd.trim();
    if (cmd.length() == 0) {
      g_httpServer->send(400, "text/plain", "Empty command");
      return;
    }

    WebCmdMsg msg{};
    strncpy(msg.text, cmd.c_str(), sizeof(msg.text) - 1);

    // Prioritize E-Stop to front of queue immediately!
    BaseType_t ok;
    if (cmd == "!" || cmd.equalsIgnoreCase("ESTOP") || cmd.equalsIgnoreCase("M112")) {
      ok = xQueueSendToFront(_cmdQueue, &msg, 0);
    } else {
      ok = xQueueSend(_cmdQueue, &msg, 0);
    }

    if (ok == pdTRUE) {
      g_httpServer->send(200, "text/plain", "Queued: " + cmd);
    } else {
      g_httpServer->send(503, "text/plain", "Command queue full");
    }
  });

  // Real-time 3-axis joint teleop endpoint: POST /api/teleop?v1=..&v2=..&v3=..
  g_httpServer->on("/api/teleop", HTTP_POST, []() {
    float v1 = g_httpServer->hasArg("v1") ? g_httpServer->arg("v1").toFloat() : 0.0f;
    float v2 = g_httpServer->hasArg("v2") ? g_httpServer->arg("v2").toFloat() : 0.0f;
    float v3 = g_httpServer->hasArg("v3") ? g_httpServer->arg("v3").toFloat() : 0.0f;
    portENTER_CRITICAL(&g_teleopMux);
    g_teleopV1 = v1; g_teleopV2 = v2; g_teleopV3 = v3;
    g_teleopPending = true;
    portEXIT_CRITICAL(&g_teleopMux);
    g_httpServer->send(200, "text/plain", "OK");
  });

  g_httpServer->begin();

  for (;;) {
    g_httpServer->handleClient();
    vTaskDelay(1); // Phan hoi nhanh nhat cho Web HMI
  }
}

void WebHMIServer::syncFromControlCore(MotionController& motion,
                                       RobotStateMachine& fsm,
                                       EndstopManager& endstops,
                                       CommandParser& parser,
                                       GripperServo& gripper,
                                       CompetitionManager& comp) {
  // 0. Apply real-time 3-axis teleop velocities immediately on Core 1
  if (g_teleopPending) {
    float v1, v2, v3;
    portENTER_CRITICAL(&g_teleopMux);
    v1 = g_teleopV1; v2 = g_teleopV2; v3 = g_teleopV3;
    g_teleopPending = false;
    portEXIT_CRITICAL(&g_teleopMux);
    motion.setTeleopJointVel(v1, v2, v3);
  }

  // 1. Drain commands sent from Web UI and execute deterministically on Core 1
  bool forceSnap = false;
  WebCmdMsg msg;
  while (_cmdQueue && xQueueReceive(_cmdQueue, &msg, 0) == pdTRUE) {
    if (strncasecmp(msg.text, "TEACH", 5) == 0 ||
        strncasecmp(msg.text, "COMP", 4) == 0 ||
        strncasecmp(msg.text, "GRIP", 4) == 0) {
      forceSnap = true;
    }
    parser.executeLine(msg.text);
  }

  // 2. Refresh telemetry snapshot at ~20 Hz (every 50ms)
  uint32_t nowMs = millis();
  if ((nowMs - _lastSnapMs) >= 50 || forceSnap) {
    _lastSnapMs = nowMs;

    StepPos st = motion.getCurrentSteps();
    JointAngles j = Kinematics::stepsToJoints(st);
    CartesianPos w = motion.getCurrentWorkCartesian();

    TelemetrySnapshot next{};
    next.x = w.x;
    next.y = w.y;
    next.z = w.z;
    next.j1 = j.j1;
    next.j2 = j.j2;
    next.j3 = j.j3;
    next.sx = st.xSteps;
    next.sy = st.ySteps;
    next.sz = st.zSteps;
    next.homed = motion.isHomed();
    next.ex = endstops.xEndstop.isTriggeredRaw();
    next.ey = endstops.yEndstop.isTriggeredRaw();
#if ENABLE_GRIPPER_SERVO && (GRIPPER_SERVO_PIN == Z_MIN_PIN)
    next.ez = false;
#else
    next.ez = endstops.zEndstop.isTriggeredRaw();
#endif
    next.qCount = motion.getQueueCount();
    next.profile = (uint8_t)motion.getSpeedProfile();
    next.overridePct = motion.getSpeedOverride();
    next.autoCycles = fsm.getAutoCycleCount();
    strncpy(next.stateName,
            comp.isRunning() ? "COMP_AUTO" : fsm.getStateName(),
            sizeof(next.stateName) - 1);

    next.gripCur   = gripper.getCurrentAngle();
    next.gripOpen  = gripper.getOpenAngle();
    next.gripClose = gripper.getCloseAngle();
    next.wristDeg = gripper.getWristAngle();
    strncpy(next.compState, comp.getRunStateName(), sizeof(next.compState) - 1);
    strncpy(next.compPhase, comp.getPhaseName(), sizeof(next.compPhase) - 1);
    next.compSlot  = comp.getActiveSlotIndex() + 1;
    next.compDone  = comp.getCompletedCount();
    next.compTotal = comp.getTotalRunCount();
    next.compMs    = comp.getElapsedMs();

    portENTER_CRITICAL(&_snapMux);
    _snap = next;
    portEXIT_CRITICAL(&_snapMux);

    // 3. Refresh waypoint & competition table caches only when modified
    uint32_t wpRev = fsm.getWaypointRevision();
    uint32_t compRev = comp.getRevision();
    if ((wpRev != _wpCacheRev || compRev != _compCacheRev) &&
        _wpMutex && xSemaphoreTake(_wpMutex, 0) == pdTRUE) {
      if (wpRev != _wpCacheRev) {
        _wpCacheCount = fsm.getWaypointCount();
        for (uint8_t i = 0; i < _wpCacheCount; i++) {
          const Waypoint* wp = fsm.getWaypoint(i);
          if (wp) _wpCache[i] = *wp;
        }
        _wpCacheRev = wpRev;
      }
      if (compRev != _compCacheRev) {
        _compCache.zClearance = comp.getZClearance();
        _compCache.preLandMm  = comp.getPreLandMm();
        for (uint8_t i = 0; i < COMP_NUM_OBJECTS; i++) {
          _compCache.slots[i] = comp.getSlot(i);
          _compCache.slotValid[i] = comp.validateSlot(i, false);
        }
        _compCacheRev = compRev;
      }
      xSemaphoreGive(_wpMutex);
    }
  }
}

#endif // ENABLE_WEB_UI
