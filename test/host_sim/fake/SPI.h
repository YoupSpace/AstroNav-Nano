#pragma once
#include "Arduino.h"
#define MSBFIRST 1
#define SPI_MODE0 0
#define SPI_MODE3 3
struct SPISettings { SPISettings() {} SPISettings(uint32_t, int, int) {} };
struct SPIClass {
  void setRX(int) {} void setSCK(int) {} void setTX(int) {} void begin() {}
  void beginTransaction(SPISettings) {} void endTransaction() {}
  uint8_t transfer(uint8_t) { return 0; }
};
extern SPIClass SPI;
