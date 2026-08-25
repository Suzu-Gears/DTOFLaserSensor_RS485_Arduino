// Minimal Arduino.h stub for host-side unit tests of DTOFLaserSensor_RS485.h.
// Provides a fake clock (millis/delay) and a scriptable Stream implementation.
#ifndef ARDUINO_STUB_H
#define ARDUINO_STUB_H

#include <stdint.h>
#include <stddef.h>
#include <vector>
#include <deque>

// --- Fake clock ---
inline uint32_t &fakeMillisRef() {
  static uint32_t t = 0;
  return t;
}
inline uint32_t millis() { return fakeMillisRef(); }
inline void delay(uint32_t ms) { fakeMillisRef() += ms; }
inline void delayMicroseconds(uint32_t us) { fakeMillisRef() += (us + 999) / 1000; }

// --- GPIO no-ops ---
constexpr int HIGH = 1;
constexpr int LOW = 0;
constexpr int OUTPUT = 1;
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}

// --- Stream ---
class Stream {
public:
  virtual ~Stream() {}
  virtual int available() = 0;
  virtual int read() = 0;
  virtual size_t write(const uint8_t *buffer, size_t size) = 0;
  virtual void flush() = 0;
};

// Scriptable stream simulating a half-duplex RS485 device:
//  - `nextResponse` is delivered `responseDelayMs` after flush() (the device replying)
//  - `echoEnabled` mirrors written bytes straight back into rx (transceiver echo)
class FakeStream : public Stream {
public:
  std::deque<uint8_t> rx;             // bytes currently readable by the host
  std::vector<uint8_t> tx;            // everything the host wrote
  std::vector<uint8_t> nextResponse;  // device response armed for the next flush()
  uint32_t responseDelayMs = 2;
  bool echoEnabled = false;

  void armResponse(std::initializer_list<uint8_t> bytes) {
    nextResponse.assign(bytes);
  }

  int available() override {
    deliverIfDue();
    return static_cast<int>(rx.size());
  }

  int read() override {
    deliverIfDue();
    if (rx.empty()) return -1;
    uint8_t b = rx.front();
    rx.pop_front();
    return b;
  }

  size_t write(const uint8_t *buffer, size_t size) override {
    tx.insert(tx.end(), buffer, buffer + size);
    if (echoEnabled) {
      rx.insert(rx.end(), buffer, buffer + size);
    }
    return size;
  }

  void flush() override {
    if (!nextResponse.empty()) {
      _scheduled = nextResponse;
      nextResponse.clear();
      _dueAt = millis() + responseDelayMs;
      _pending = true;
    }
  }

private:
  std::vector<uint8_t> _scheduled;
  uint32_t _dueAt = 0;
  bool _pending = false;

  void deliverIfDue() {
    if (_pending && static_cast<int32_t>(millis() - _dueAt) >= 0) {
      rx.insert(rx.end(), _scheduled.begin(), _scheduled.end());
      _scheduled.clear();
      _pending = false;
    }
  }
};

#endif  // ARDUINO_STUB_H
