#pragma once
#include <Arduino.h>

// ============================================================================
//  ROBOT ARM 4-DOF (3-AXIS ARM CONTROLLER) - PRO FIRMWARE CONFIGURATION
//  Hardware: WeMOS D1 R32 (ESP32) + CNC Shield v3 + 3x NEMA17 + 3x A4988
//  Scope: Arm positioning ONLY (Gripper servo is intentionally decoupled)
// ============================================================================

// --- Serial Communication ---
#define SERIAL_BAUDRATE 115200

// --- Mechanical Geometry (mm) - robotArm_v0.81 defaults ---
#define LOW_SHANK_LENGTH     140.0f   // Lower arm (shoulder pivot to elbow pivot)
#define HIGH_SHANK_LENGTH    120.0f   // Upper arm (elbow pivot to wrist bearing)
#define END_EFFECTOR_OFFSET  54.0f    // Wrist bearing to gripper midpoint

// --- Home Pose Coordinates (after G28) ---
// Lower shank vertical (90 deg), Upper shank horizontal (0 deg), Base facing front (0 deg)
#define INITIAL_X 0.0f
#define INITIAL_Y (HIGH_SHANK_LENGTH + END_EFFECTOR_OFFSET)
#define INITIAL_Z LOW_SHANK_LENGTH

// --- Stepper & Mechanical Drive Parameters ---
// NEMA 17 (1.8 deg = 200 steps/rev), A4988 with 3 jumpers = 1/16 microstepping
#define MOTOR_STEPS_PER_REV  200.0f
#define MICROSTEPS           16.0f
#define STEPS_PER_MOTOR_REV  (MOTOR_STEPS_PER_REV * MICROSTEPS) // 3200 steps/rev

// Gear ratios (20T pulley on motor -> printed gear on arm)
#define X_GEAR_RATIO  4.5f   // Upper Shank (Elbow)
#define Y_GEAR_RATIO  4.5f   // Lower Shank (Shoulder)
#define Z_GEAR_RATIO  4.5f   // Base Rotation (Main Body)

#define X_STEPS_PER_DEG  ((STEPS_PER_MOTOR_REV * X_GEAR_RATIO) / 360.0f) // 40.0 steps/deg
#define Y_STEPS_PER_DEG  ((STEPS_PER_MOTOR_REV * Y_GEAR_RATIO) / 360.0f) // 40.0 steps/deg
#define Z_STEPS_PER_DEG  ((STEPS_PER_MOTOR_REV * Z_GEAR_RATIO) / 360.0f) // 40.0 steps/deg

// --- Motor Direction Inversion (flip true/false if an axis moves opposite) ---
#define X_INVERT_DIR  true
#define Y_INVERT_DIR  false
#define Z_INVERT_DIR  false

// --- Endstop Logic & Calibration ---
#define X_ENDSTOP_TRIGGER_HIGH  false
#define Y_ENDSTOP_TRIGGER_HIGH  false
#define Z_ENDSTOP_TRIGGER_HIGH  false
#define ENDSTOP_DEBOUNCE_COUNT  5

// Homing steps from endstop to exact 90-degree home pose
#define X_HOME_STEPS  1020L   // Upper shank: steps from X-endstop down to horizontal
#define Y_HOME_STEPS  1900L   // Lower shank: steps from Y-endstop forward to vertical
#define Z_HOME_STEPS  3640L   // Base: steps from Z-endstop CCW to facing front

// Axis enable flags
#define ENABLE_Z_AXIS           true

// Two-stage precision homing parameters (nhanh hon ~35% + tang gioi han chong timeout)
#define HOMING_FAST_DELAY_US    1050    // Fast seek step interval (us)
#define HOMING_SLOW_DELAY_US    1600    // Slow re-probe & backoff step interval (us)
#define HOMING_RAMP_START_US    2000    // Soft accel/decel start/end interval (us)
#define HOMING_RAMP_STEPS       180     // Number of accel/decel ramp steps at each end
#define HOMING_BACKOFF_STEPS    160     // Back-off steps before slow re-probe
#define HOMING_MAX_SEEK_STEPS   30000L  // Safety timeout limit during seek

// Homing seek directions (toward endstop: +1 or -1)
#define Y_HOME_SEEK_DIR  -1
#define X_HOME_SEEK_DIR  -1
#define Z_HOME_SEEK_DIR  +1

// --- Workspace & Joint Safety Limits ---
#define R_MIN   75.0f
#define R_MAX   (LOW_SHANK_LENGTH + HIGH_SHANK_LENGTH + END_EFFECTOR_OFFSET - 10.0f)
#define Z_MIN   -60.0f
#define Z_MAX   230.0f

// Joint angle soft limits (degrees) - đã nới rộng để hạ/vươn sâu hơn
#define J1_MIN_DEG   -90.0f
#define J1_MAX_DEG    90.0f
#define J2_MIN_DEG    15.0f    // Giảm từ 30.0 -> 15.0 (cho phép vai vươn thấp hơn)
#define J2_MAX_DEG   135.0f
#define J3_MIN_DEG   -75.0f    // Giảm từ -55.0 -> -75.0 (cho phép khuỷu chúi sâu hơn)
#define J3_MAX_DEG    55.0f

// Inter-link mechanical collision guard
#define INTERLINK_MIN_DEG  25.0f   // Giảm từ 35.0 -> 25.0
#define INTERLINK_MAX_DEG 160.0f   // Tăng từ 150.0 -> 160.0

// --- Motion & Trajectory Defaults ---
#define DEFAULT_FEEDRATE_MMS     80.0f
#define MIN_FEEDRATE_MMS          5.0f
#define MAX_FEEDRATE_MMS        220.0f
#define DEFAULT_JOINT_SPEED_DPS  60.0f
#define MAX_JOINT_SPEED_DPS     140.0f
#define DEFAULT_ACCEL_FRACTION    0.25f
#define MOTION_QUEUE_SIZE        32
#define INTERP_TICK_US          250      // 4 kHz interpolation
#define ARC_SEGMENT_MM            2.0f

// --- Teach & Auto Mode Parameters ---
#define MAX_WAYPOINTS            64
#define DEFAULT_JOG_STEP_MM       5.0f
#define DEFAULT_JOG_STEP_DEG      5.0f
#define DEFAULT_JOG_SPEED_MMS    55.0f
#define DEFAULT_JOG_SPEED_DPS    45.0f

// --- Servo Gripper Parameters (Enabled on CNC Shield Z+ / GPIO 23) ---
#define ENABLE_GRIPPER_SERVO      true
#define GRIPPER_MIN_PULSE_US      500.0f
#define GRIPPER_MAX_PULSE_US     2500.0f
#define GRIPPER_MIN_DEG             0.0f
#define GRIPPER_MAX_DEG           180.0f
#define GRIPPER_OPEN_DEG          115.0f
#define GRIPPER_CLOSE_DEG          35.0f
#define WRIST_CENTER_DEG           90
#define GRIPPER_DEFAULT_RAMP_DPS  260.0f
#define GRIPPER_DELICATE_RAMP_DPS 110.0f

// --- Competition 5-Object Pick-and-Place Defaults ---
#define COMP_NUM_OBJECTS            5
#define COMP_DEFAULT_Z_CLEARANCE   45.0f
#define COMP_DEFAULT_PRELAND_MM    14.0f
#define COMP_NORMAL_TRAVEL_MMS     95.0f
#define COMP_NORMAL_APPROACH_MMS   35.0f
#define COMP_DELICATE_TRAVEL_MMS   65.0f
#define COMP_DELICATE_APPROACH_MMS 20.0f
#define COMP_DEFAULT_GRIP_DWELL_MS 450

// --- Built-in Wi-Fi Web HMI (Direct AP Mode on Core 0, Lowest Latency) ---
// Connect laptop/phone to Wi-Fi "RobotArm-4DOF-PRO" (pass: 12345678) -> http://192.168.4.1
#define ENABLE_WEB_UI            true
#define WIFI_AP_SSID             "RobotArm-4DOF-PRO"
#define WIFI_AP_PASSWORD         "12345678"
#define WEB_SERVER_PORT          80
#define WEB_CMD_QUEUE_LEN        16
