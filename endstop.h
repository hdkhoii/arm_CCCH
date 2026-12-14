#pragma once
#include <Arduino.h>

class EndstopSwitch {
public:
  EndstopSwitch(uint8_t pin, bool triggerHigh);
  void begin();
  bool isTriggeredRaw() const;
  bool isTriggeredDebounced() const;

private:
  uint8_t _pin;
  bool _triggerHigh;
};

class EndstopManager {
public:
  EndstopManager();
  void begin();
  void printReport() const;

  EndstopSwitch xEndstop; // Upper shank
  EndstopSwitch yEndstop; // Lower shank
  EndstopSwitch zEndstop; // Base rotation
};
