// Native-host Arduino shim for compiling the real firmware control core on Linux.
// Provides only the subset of the Arduino API that the firmware sources (and the
// headers they pull in) actually use. Header-only: every symbol is `inline`.
#ifndef ARDUINO_SHIM_H
#define ARDUINO_SHIM_H

#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

// ===== Arduino constants =====
#define PI 3.1415926535897932384626433832795f
#define HALF_PI 1.5707963267948966192313216916398f
#define TWO_PI 6.283185307179586476925286766559f
#define DEG_TO_RAD 0.017453292519943295769236907684886f
#define RAD_TO_DEG 57.295779513082320876798154814105f

#define HIGH 0x1
#define LOW 0x0
#define INPUT 0x0
#define OUTPUT 0x1
#define INPUT_PULLUP 0x2

typedef uint8_t byte;
typedef bool boolean;

// ===== math helpers (Arduino wmath) =====
// abs() is provided as overloads instead of the Arduino macro so that including
// <cmath>/<cstdlib> afterwards cannot break; overload resolution still picks the
// exact float version, so abs(float) never truncates to int.
inline float abs(float x) { return std::fabs(x); }
inline double abs(double x) { return std::fabs(x); }

#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#define sq(x) ((x) * (x))
#define radians(deg) ((deg) * DEG_TO_RAD)
#define degrees(rad) ((rad) * RAD_TO_DEG)

// ===== time: deterministic virtual clock =====
// The clock starts at 0 and only moves when delay()/delayMicroseconds() is
// called, so native tests are reproducible. Firmware code that reads
// millis()/micros() sees a stable value unless the test advances it.
inline unsigned long& shimClockMs() {
  static unsigned long t = 0;
  return t;
}
inline unsigned long millis() { return shimClockMs(); }
inline unsigned long micros() { return shimClockMs() * 1000UL; }
inline void delay(unsigned long ms) { shimClockMs() += ms; }
inline void delayMicroseconds(unsigned int us) { shimClockMs() += (us + 999U) / 1000U; }
inline void yield() {}

// ===== GPIO / ADC stubs =====
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t, uint8_t) {}
inline int digitalRead(uint8_t) { return LOW; }
inline int analogRead(uint8_t) { return 0; }
inline void analogWrite(uint8_t, int) {}
inline void analogReadResolution(int) {}

// ===== Serial stub =====
// Writes go to stdout; input is always empty.
class HardwareSerial {
 public:
  void begin(unsigned long = 115200) {}
  void end() {}
  int available() { return 0; }
  int read() { return -1; }
  int peek() { return -1; }
  void flush() { std::fflush(stdout); }

  size_t write(uint8_t c) {
    std::fputc(c, stdout);
    return 1;
  }
  size_t write(const uint8_t* buf, size_t n) {
    std::fwrite(buf, 1, n, stdout);
    return n;
  }

  size_t print(const char* s) {
    if (!s) return 0;
    std::fputs(s, stdout);
    return std::strlen(s);
  }
  size_t print(char c) {
    std::fputc(c, stdout);
    return 1;
  }
  size_t print(int v) { return static_cast<size_t>(std::printf("%d", v)); }
  size_t print(unsigned int v) { return static_cast<size_t>(std::printf("%u", v)); }
  size_t print(long v) { return static_cast<size_t>(std::printf("%ld", v)); }
  size_t print(unsigned long v) { return static_cast<size_t>(std::printf("%lu", v)); }
  size_t print(double v, int digits = 2) { return static_cast<size_t>(std::printf("%.*f", digits, v)); }

  size_t println() {
    std::fputc('\n', stdout);
    return 1;
  }
  template <typename T>
  size_t println(T v) {
    size_t n = print(v);
    std::fputc('\n', stdout);
    return n + 1;
  }

  int printf(const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    int n = std::vprintf(fmt, ap);
    va_end(ap);
    return n;
  }
};
inline HardwareSerial Serial;

#endif  // ARDUINO_SHIM_H
