#include "gripper_servo.h"
#include <Preferences.h>
#include <math.h>

static Preferences g_gripPrefs;
static const char* GRIP_NVS_NS = "arm4dof_grip";

// ESP32 LEDC 50Hz PWM settings
static const uint32_t SERVO_PWM_FREQ_HZ = 50;
static const uint8_t  SERVO_PWM_RES_BITS = 16;
static bool attachServo(uint8_t pin, uint8_t channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttachChannel(pin, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS, channel);
#else
  if (!ledcSetup(channel, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS)) return false;
  ledcAttachPin(pin, channel);
  return true;
#endif
}

static bool writeServo(uint8_t pin, uint8_t channel, float deg) {
  const float pulseUs = GRIPPER_MIN_PULSE_US + deg / 180.0f * (GRIPPER_MAX_PULSE_US - GRIPPER_MIN_PULSE_US);
  const uint32_t duty = lroundf(pulseUs * 65535.0f / 20000.0f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcWrite(pin, duty);
#else
  ledcWrite(channel, duty);
  return true;
#endif
}

bool GripperServo::setWristAngle(int deg) {
  if (_wristDeg < 0 || deg < 0 || deg > 180) return false;
  if (!writeServo(WRIST_SERVO_PIN, 1, deg)) return false;
  _wristDeg = deg;
  return true;
}

GripperServo::GripperServo()
  : _currentDeg(GRIPPER_OPEN_DEG),
    _targetDeg(GRIPPER_OPEN_DEG),
    _rampDps(GRIPPER_DEFAULT_RAMP_DPS),
    _openDeg(GRIPPER_OPEN_DEG),
    _closeDeg(GRIPPER_CLOSE_DEG),
    _lastUpdateUs(0),
    _initialized(false) {}

void GripperServo::begin() {
  if (attachServo(WRIST_SERVO_PIN, 1) && writeServo(WRIST_SERVO_PIN, 1, WRIST_CENTER_DEG)) {
    _wristDeg = WRIST_CENTER_DEG;
  } else {
    Serial.println("WRIST ERR: PWM unavailable");
  }
  loadCalibration();
  _currentDeg = _openDeg;
  _targetDeg = _openDeg;
  _lastUpdateUs = micros();

#if ENABLE_GRIPPER_SERVO
  _initialized = attachServo(GRIPPER_SERVO_PIN, 0);
  if (!_initialized) {
    Serial.println("GRIPPER ERR: PWM unavailable");
    return;
  }
  writeHardwareAngle(_currentDeg);
  Serial.printf("GRIPPER: Servo ready on GPIO %d (Open=%.0f deg, Close=%.0f deg)\r\n",
                GRIPPER_SERVO_PIN, _openDeg, _closeDeg);
#else
  Serial.println("GRIPPER: Servo output disabled in config.h (ENABLE_GRIPPER_SERVO=false)");
#endif
}

void GripperServo::writeHardwareAngle(float deg) {
#if ENABLE_GRIPPER_SERVO
  if (!_initialized) return;
  if (deg < GRIPPER_MIN_DEG) deg = GRIPPER_MIN_DEG;
  if (deg > GRIPPER_MAX_DEG) deg = GRIPPER_MAX_DEG;

  writeServo(GRIPPER_SERVO_PIN, 0, deg);
#else
  (void)deg;
#endif
}

void GripperServo::setAngle(float deg, float rampDps) {
  if (deg < GRIPPER_MIN_DEG) deg = GRIPPER_MIN_DEG;
  if (deg > GRIPPER_MAX_DEG) deg = GRIPPER_MAX_DEG;
  _targetDeg = deg;
  _rampDps = rampDps;
  _lastUpdateUs = micros();

  if (rampDps <= 0.0f) {
    _currentDeg = _targetDeg;
    writeHardwareAngle(_currentDeg);
  }
}

void GripperServo::open(float rampDps) {
  setAngle(_openDeg, rampDps);
}

void GripperServo::close(float rampDps) {
  setAngle(_closeDeg, rampDps);
}

void GripperServo::closeTo(float deg, float rampDps) {
  setAngle(deg, rampDps);
}

void GripperServo::setOpenAngle(float deg) {
  if (deg < GRIPPER_MIN_DEG) deg = GRIPPER_MIN_DEG;
  if (deg > GRIPPER_MAX_DEG) deg = GRIPPER_MAX_DEG;
  _openDeg = deg;
}

void GripperServo::setCloseAngle(float deg) {
  if (deg < GRIPPER_MIN_DEG) deg = GRIPPER_MIN_DEG;
  if (deg > GRIPPER_MAX_DEG) deg = GRIPPER_MAX_DEG;
  _closeDeg = deg;
}

void GripperServo::update() {
  if (!isMoving()) return;

  uint32_t nowUs = micros();
  uint32_t dtUs = nowUs - _lastUpdateUs;
  if (dtUs < 5000) return; // Update servo ramp at 200 Hz (5 ms)
  _lastUpdateUs = nowUs;

  float dtSec = (float)dtUs / 1000000.0f;
  float maxStep = (_rampDps > 1.0f ? _rampDps : 360.0f) * dtSec;
  float diff = _targetDeg - _currentDeg;

  if (fabsf(diff) <= maxStep) {
    _currentDeg = _targetDeg;
  } else {
    _currentDeg += (diff > 0.0f ? maxStep : -maxStep);
  }
  writeHardwareAngle(_currentDeg);
}

bool GripperServo::saveCalibration() {
  if (!g_gripPrefs.begin(GRIP_NVS_NS, false)) return false;
  const float angles[] = {_openDeg, _closeDeg};
  bool saved = g_gripPrefs.putBytes("anglesV2", angles, sizeof(angles)) == sizeof(angles);
  g_gripPrefs.end();
  if (!saved) return false;
  Serial.printf("GRIPPER: Saved calibration (Open=%.0f, Close=%.0f)\r\n", _openDeg, _closeDeg);
  return true;
}

bool GripperServo::loadCalibration() {
  if (!g_gripPrefs.begin(GRIP_NVS_NS, true)) return false;
  float angles[2];
  if (g_gripPrefs.getBytes("anglesV2", angles, sizeof(angles)) == sizeof(angles)) {
    setOpenAngle(angles[0]);
    setCloseAngle(angles[1]);
  } else {
    // Legacy calibration was saved with the jaws reversed.
    float a = g_gripPrefs.getFloat("open", GRIPPER_CLOSE_DEG);
    float b = g_gripPrefs.getFloat("close", GRIPPER_OPEN_DEG);
    setOpenAngle(fmaxf(a, b));
    setCloseAngle(fminf(a, b));
  }
  g_gripPrefs.end();
  return true;
}
