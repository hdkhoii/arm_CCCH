// ============================================================================
//  full_arm.ino (robotArm_ESP32_Pro — Competition Edition)
//  4-DOF Robot Arm Controller + Native Servo Gripper + 5-Object Pick & Place
//  MCU: WeMOS D1 R32 (ESP32) + CNC Shield v3 + 3x NEMA 17 + 3x A4988 (1/16)
//  Grip Z+ / GPIO23, wrist X+ / GPIO13
//  X switch SpnEn / GPIO19, Z switch SpnDir / GPIO18
//
//  Competition Control Highlights:
//    1. Analytical IK/FK with Inter-Link Collision & Workspace Guards
//    2. 5th-Order Quintic S-Curve (Minimum-Jerk) @ 2 kHz — zero bounce for Egg & Sphere
//    3. Two-Stage Precision Homing (Fast Seek + Slow Re-Probe)
//    4. Native ESP32 LEDC Servo Gripper with Smooth Ramping (M3/M5 + per-object grip deg)
//    5. 5-Object Pick-and-Place Engine (Safe-Z + Soft-Landing + Linear Tray Interpolation)
//    6. Dual-Core Web HMI (Core 0 Wi-Fi AP 192.168.4.1, Core 1 Real-Time Motion) + NVS Flash
// ============================================================================

#include <Arduino.h>
#include "config.h"
#include "pinout_wemosD1R32.h"
#include "stepper_driver.h"
#include "endstop.h"
#include "kinematics.h"
#include "motion.h"
#include "gripper_servo.h"
#include "teach_auto.h"
#include "competition.h"
#include "command_parser.h"
#include "web_server.h"

StepperManager     g_steppers;
EndstopManager     g_endstops;
MotionController   g_motion(g_steppers, g_endstops);
GripperServo       g_gripper;
RobotStateMachine  g_fsm(g_motion, g_steppers);
CompetitionManager g_comp(g_motion, g_steppers, g_gripper);
CommandParser      g_parser(g_motion, g_fsm, g_steppers, g_endstops);
#if ENABLE_WEB_UI
WebHMIServer       g_webHMI;
#endif

// Legacy tag callback (0 = open, 1 = close)
void onGripperTag(int8_t tag) {
  if (tag == 0) g_gripper.open();
  else if (tag == 1) g_gripper.close();
}

// Direct synchronized servo action from motion queue (angle + smooth ramp speed)
void onGripperServoAction(float angleDeg, float rampDps) {
  g_gripper.setAngle(angleDeg, rampDps);
}

void setup() {
  Serial.begin(SERIAL_BAUDRATE);
  delay(200);

#ifdef HW_ESTOP_PIN
  pinMode(HW_ESTOP_PIN, INPUT_PULLUP);
#endif

  g_steppers.begin();
  g_endstops.begin();
  g_motion.begin();
  g_gripper.begin();

  g_motion.setGripperHookCallback(onGripperTag);
  g_motion.setGripperActionCallback(onGripperServoAction);

  g_fsm.begin();
  g_comp.begin();
  g_parser.attachGripper(&g_gripper);
  g_parser.attachCompetition(&g_comp);
  g_parser.begin();

#if ENABLE_WEB_UI
  g_webHMI.begin(); // Launches Wi-Fi AP & Competition Web HMI on Core 0
#endif

  Serial.println();
  Serial.println(F("=========================================================="));
  Serial.println(F("  Robot Arm ESP32 PRO — COMPETITION EDITION Online"));
  Serial.println(F("  Core 1: 2kHz Quintic S-Curve | Core 0: Competition HMI"));
  Serial.println(F("  Gripper Servo: GPIO 23 (CNC Shield Z+) -> M3 / M5 / GRIP"));
  Serial.println(F("  Web HMI: Wi-Fi 'RobotArm-4DOF-PRO' -> http://192.168.4.1"));
  Serial.println(F("  Send G28 to Home, COMP LIST for 5 objects, or HELP."));
  Serial.println(F("=========================================================="));
}

void loop() {
#ifdef HW_ESTOP_PIN
  if (digitalRead(HW_ESTOP_PIN) == LOW && !g_fsm.isEStop()) {
    g_comp.stop();
    g_fsm.triggerEStop();
  }
#endif

  // 1. Process Serial commands & instant '!' E-Stop (non-blocking)
  g_parser.update();

  // 2. Sync commands & live telemetry with Core 0 Web HMI (non-blocking)
#if ENABLE_WEB_UI
  g_webHMI.syncFromControlCore(g_motion, g_fsm, g_endstops, g_parser, g_gripper, g_comp);
#endif

  // 3. Run 2 kHz S-Curve trajectory interpolation, homing, & stepper pulses
  g_motion.update();

  // 4. Smooth non-blocking servo gripper ramping (200 Hz)
  g_gripper.update();

  // 5. Advance Competition 5-Object Auto Engine & Classic Teach/Auto FSM
  g_comp.update();
  g_fsm.update();
}
