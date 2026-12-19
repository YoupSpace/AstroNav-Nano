#pragma once
#include "Arduino.h"
#define NEO_GRB 0
#define NEO_KHZ800 0
class Adafruit_NeoPixel {
 public:
  uint16_t n; uint32_t px[8] = {0};
  Adafruit_NeoPixel(uint16_t c, int, int) : n(c) {}
  void begin() {} void show() {} void updateLength(uint16_t c) { n = c; }
  uint16_t numPixels() const { return n; }
  static uint32_t Color(uint8_t r, uint8_t g, uint8_t b) { return ((uint32_t)r << 16) | ((uint32_t)g << 8) | b; }
  void setPixelColor(uint16_t i, uint32_t c) { if (i < 8) px[i] = c; }
};
