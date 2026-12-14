#include "endstop.h"
#include "config.h"
#include "pinout_wemosD1R32.h"

EndstopSwitch::EndstopSwitch(uint8_t pin, bool triggerHigh)
  : _pin(pin), _triggerHigh(triggerHigh) {}

void EndstopSwitch::begin() {
  pinMode(_pin, INPUT_PULLUP);
}

bool EndstopSwitch::isTriggeredRaw() const {
  bool state = (digitalRead(_pin) == HIGH);
  return _triggerHigh ? state : !state;
}

bool EndstopSwitch::isTriggeredDebounced() const {
  if (!isTriggeredRaw()) return false; // Fast path: khong chan xung step khi chua cham cong tac
  int hits = 0;
  for (int i = 0; i < ENDSTOP_DEBOUNCE_COUNT; i++) {
    if (isTriggeredRaw()) hits++;
    delayMicroseconds(100);
  }
  return hits >= (ENDSTOP_DEBOUNCE_COUNT - 1);
}

EndstopManager::EndstopManager()
  : xEndstop(X_MIN_PIN, X_ENDSTOP_TRIGGER_HIGH),
    yEndstop(Y_MIN_PIN, Y_ENDSTOP_TRIGGER_HIGH),
    zEndstop(Z_MIN_PIN, Z_ENDSTOP_TRIGGER_HIGH) {}

void EndstopManager::begin() {
  xEndstop.begin();
  yEndstop.begin();
#if !(ENABLE_GRIPPER_SERVO && (GRIPPER_SERVO_PIN == Z_MIN_PIN))
  zEndstop.begin();
#endif
}

void EndstopManager::printReport() const {
  Serial.printf("ENDSTOPS | X(Upper): %s | Y(Lower): %s | Z(Base): %s\r\n",
                xEndstop.isTriggeredDebounced() ? "TRIGGERED" : "open",
                yEndstop.isTriggeredDebounced() ? "TRIGGERED" : "open",
#if ENABLE_GRIPPER_SERVO && (GRIPPER_SERVO_PIN == Z_MIN_PIN)
                "N/A (Z+ used by Servo)");
#else
                zEndstop.isTriggeredDebounced() ? "TRIGGERED" : "open");
#endif
}
