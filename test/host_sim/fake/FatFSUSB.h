#pragma once
#include "Arduino.h"
struct FatFSUSBClass {
  void onUnplug(void (*)(uint32_t)) {} void driveReady(bool (*)(uint32_t)) {}
  bool begin() { return true; } void end() {}
};
extern FatFSUSBClass FatFSUSB;
