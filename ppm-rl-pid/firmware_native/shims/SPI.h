// Native-host SPI shim: enough of the Arduino SPI API to compile the
// firmware's sensor driver headers. No hardware is touched.
#ifndef SPI_SHIM_H
#define SPI_SHIM_H

#include <cstddef>
#include <cstdint>

#define MSBFIRST 1
#define LSBFIRST 0
#define SPI_MODE0 0x00
#define SPI_MODE1 0x01
#define SPI_MODE2 0x02
#define SPI_MODE3 0x03

class SPISettings {
 public:
  SPISettings() = default;
  SPISettings(uint32_t clock, uint8_t bitOrder, uint8_t dataMode)
      : clock_(clock), bitOrder_(bitOrder), dataMode_(dataMode) {}

  uint32_t clock() const { return clock_; }

 private:
  uint32_t clock_ = 1000000;
  uint8_t bitOrder_ = MSBFIRST;
  uint8_t dataMode_ = SPI_MODE0;
};

class SPIClass {
 public:
  void begin() {}
  void end() {}
  void beginTransaction(const SPISettings&) {}
  void endTransaction() {}

  uint8_t transfer(uint8_t data) { return data; }
  uint16_t transfer16(uint16_t data) { return data; }
  void transfer(void*, size_t) {}
};

inline SPIClass SPI;

#endif  // SPI_SHIM_H
