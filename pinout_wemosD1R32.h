#pragma once
#include <Arduino.h>

// ============================================================================
//  PINOUT: WeMOS D1 R32 (ESP32) + CNC Shield v3
//  IMPORTANT HARDWARE MOD (per wiring diagram):
//    - Insert 3 microstepping jumpers in X, Y, Z slots (1/16 step for A4988)
//    - Cut & remove the 10k pull-up resistor on CNC Shield v3 connected to D8/EN
//      (GPIO 12 is an ESP32 boot strapping pin and must NOT be pulled HIGH at boot!)
// ============================================================================

// --- Stepper STEP pins (CNC Shield: X=D2, Y=D3, Z=D4) ---
#define X_STEP_PIN          26   // Uno D2  -> Slot X STEP -> Upper Shank (Elbow)
#define Y_STEP_PIN          25   // Uno D3  -> Slot Y STEP -> Lower Shank (Shoulder)
#define Z_STEP_PIN          17   // Uno D4  -> Slot Z STEP -> Main Body (Base Rotation)

// --- Stepper DIR pins (CNC Shield: X=D5, Y=D6, Z=D7) ---
#define X_DIR_PIN           16   // Uno D5  -> Slot X DIR
#define Y_DIR_PIN           27   // Uno D6  -> Slot Y DIR
#define Z_DIR_PIN           14   // Uno D7  -> Slot Z DIR

// --- Shared Stepper Enable pin (CNC Shield D8, Active LOW) ---
#define STEPPERS_ENABLE_PIN 12   // Uno D8

// X+ and X- share D9. Move the X switch to D12 (SpnEn) and GND.
#define WRIST_SERVO_PIN     13   // D9 / X+ rotation PWM
#define X_MIN_PIN           19   // D12 / SpnEn -> Upper Shank Endstop
static_assert(WRIST_SERVO_PIN != X_MIN_PIN, "X switch and wrist need separate pins");
#define Y_MIN_PIN            5   // Uno D10 -> Lower Shank Endstop
#define Z_MIN_PIN           18   // D13 / SpnDir -> Base rotation switch to GND

// --- Gripper Servo PWM pin (CNC Shield Z+ / Uno D11 -> GPIO 23) ---
// Z+ and Z- share D11. Leave Z- empty while the gripper uses Z+.
// IMPORTANT: Power the servo from an external 5V/6V UBEC with COMMON GND to ESP32!
// Do NOT power a high-torque servo from the ESP32 5V pin (prevents brown-out resets).
#define GRIPPER_SERVO_PIN   23   // Uno D11 (Z+ pin on CNC Shield v3)

// --- Optional External Emergency Stop Button (Active LOW, CNC Shield Abort/A0) ---
// Uncomment to enable physical hardware E-Stop button on GPIO 2 (Uno A0)
// #define HW_ESTOP_PIN      2
