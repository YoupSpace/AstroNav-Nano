#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdarg>
#include <cmath>
#include <string>
#include <algorithm>
#include <math.h>
#include <ctype.h>
typedef uint8_t byte;
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#define INPUT_PULLUP 2
#define INPUT_PULLDOWN 3
// virtual clock
extern uint64_t simUs;
void simAdvanceUs(uint64_t us);   // advances clock and runs background (none)
inline uint32_t millis() { return (uint32_t)(simUs / 1000); }
inline uint32_t micros() { return (uint32_t)simUs; }
inline void delay(uint32_t ms) { simAdvanceUs((uint64_t)ms * 1000); }
inline void delayMicroseconds(uint32_t us) { simAdvanceUs(us); }
void pinMode(uint8_t, uint8_t);
void digitalWrite(uint8_t pin, uint8_t v);
int digitalRead(uint8_t pin);
int analogRead(uint8_t pin);
inline void analogReadResolution(int) {}
long random(long a, long b);
inline long random(long b) { return random(0, b); }
inline void randomSeed(unsigned long) {}
inline uint32_t rp2040_dummy() { return 0; }
class String {
 public:
  std::string s;
  String() {}
  String(const char *c) : s(c ? c : "") {}
  String(const std::string &x) : s(x) {}
  String(char c) : s(1, c) {}
  String(int v) : s(std::to_string(v)) {}
  String(unsigned v) : s(std::to_string(v)) {}
  String(long v) : s(std::to_string(v)) {}
  String(unsigned long v) : s(std::to_string(v)) {}
  String(int v, int base) { char b[40]; snprintf(b, 40, base == 16 ? "%x" : "%d", v); s = b; }
  const char *c_str() const { return s.c_str(); }
  size_t length() const { return s.size(); }
  String &operator+=(const String &o) { s += o.s; return *this; }
  String &operator+=(const char *o) { s += o; return *this; }
  String &operator+=(char c) { s += c; return *this; }
  String operator+(const String &o) const { return String(s + o.s); }
  String operator+(const char *o) const { return String(s + o); }
  bool operator==(const char *o) const { return s == o; }
  bool operator==(const String &o) const { return s == o.s; }
  bool operator!=(const char *o) const { return s != o; }
  char operator[](size_t i) const { return s[i]; }
  void toUpperCase() { for (auto &c : s) c = toupper(c); }
  void trim() { while (!s.empty() && isspace(s.back())) s.pop_back(); size_t i = 0; while (i < s.size() && isspace(s[i])) i++; s.erase(0, i); }
  int toInt() const { return atoi(s.c_str()); }
  bool startsWith(const char *p) const { return s.rfind(p, 0) == 0; }
  String substring(size_t a) const { return String(s.substr(a)); }
  String substring(size_t a, size_t b) const { return String(s.substr(a, b - a)); }
  int indexOf(char c) const { auto p = s.find(c); return p == std::string::npos ? -1 : (int)p; }
};
class Print {
 public:
  virtual size_t write(uint8_t c) = 0;
  virtual size_t write(const uint8_t *b, size_t n) { for (size_t i = 0; i < n; i++) write(b[i]); return n; }
  size_t print(const char *t) { return write((const uint8_t *)t, strlen(t)); }
  size_t print(const String &t) { return print(t.c_str()); }
  size_t print(char c) { return write((uint8_t)c); }
  size_t print(int v) { return printf("%d", v); }
  size_t print(unsigned v) { return printf("%u", v); }
  size_t print(long v) { return printf("%ld", v); }
  size_t print(unsigned long v) { return printf("%lu", v); }
  size_t print(double v, int d = 2) { return printf("%.*f", d, v); }
  size_t println() { return print("\n"); }
  template <class T> size_t println(const T &t) { size_t n = print(t); return n + print("\n"); }
  size_t println(double v, int d) { size_t n = print(v, d); return n + print("\n"); }
  size_t printf(const char *fmt, ...) __attribute__((format(printf, 2, 3))) {
    char buf[1024]; va_list a; va_start(a, fmt); int n = vsnprintf(buf, sizeof buf, fmt, a); va_end(a);
    return write((const uint8_t *)buf, n < 0 ? 0 : std::min<size_t>(n, sizeof buf - 1));
  }
  void flush() {}
};
class Stream : public Print {
 public:
  virtual int available() = 0;
  virtual int read() = 0;
  size_t readBytesUntil(char term, char *buf, size_t len) {
    size_t i = 0; while (i < len) { int c = read(); if (c < 0 || c == term) break; buf[i++] = (char)c; } return i;
  }
};
class SerialPort : public Stream {
 public:
  bool echo = false;
  std::string out;
  void begin(unsigned long) {}
  operator bool() const { return true; }
  size_t write(uint8_t c) override { if (echo) fputc(c, stdout); out += (char)c; if (out.size() > 200000) out.erase(0, 100000); return 1; }
  using Print::write;
  int available() override { return 0; }
  int read() override { return -1; }
  int availableForWrite() { return 1024; }
};
extern SerialPort Serial;
struct RP2040 {
  enum resetReason_t { UNKNOWN_RESET, PWRON_RESET, RUN_PIN_RESET, SOFT_RESET, WDT_RESET, DEBUG_RESET, GLITCH_RESET, BROWNOUT_RESET };
  resetReason_t getResetReason() { return PWRON_RESET; }
  void reboot() {}
  uint32_t getFreeHeap() { return 100000; }
};
extern RP2040 rp2040;
inline float analogReadTemp() { return 25.0f; }
inline void tone(uint8_t, unsigned int, unsigned long = 0) {}
inline void noTone(uint8_t) {}
