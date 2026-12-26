// Host-side stand-in for the Arduino core: a simulated clock, pins and external interrupt.
//
// It models the two hardware facts the sketch depends on:
//  - while interrupts are disabled millis() stands still (the timer 0 overflow is not served);
//  - while interrupts are disabled the external interrupt latches ONE pending edge, the others are lost.
#pragma once

#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

typedef uint8_t byte;
typedef bool boolean;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define FALLING 2
#define LED_BUILTIN 13
#define A0 14

class __FlashStringHelper;
#define F(text) reinterpret_cast<const __FlashStringHelper*>(text)

namespace sim {
struct Board {
  bool interruptsEnabled = true;
  bool pendingEdge = false;
  void (*isr)() = nullptr;
  uint64_t realMicros = 0;     // wall clock
  uint64_t countedMicros = 0;  // what millis() sees
  double pulsesPerSecond = 0;
  double pulsePhase = 0;
  int pinLevel[32] = {};
  int pinModes[32] = {};
};
inline Board board;

inline void edge() {
  if (!board.isr) return;
  if (board.interruptsEnabled) board.isr();
  else board.pendingEdge = true;
}

// Lets real time pass, generating flow sensor pulses at the configured rate.
inline void advance(unsigned long ms) {
  for (unsigned long i = 0; i < ms; i++) {
    board.realMicros += 1000;
    if (board.interruptsEnabled) board.countedMicros += 1000;
    board.pulsePhase += board.pulsesPerSecond / 1000.0;
    while (board.pulsePhase >= 1.0) {
      board.pulsePhase -= 1.0;
      edge();
    }
  }
}
}  // namespace sim

inline void noInterrupts() { sim::board.interruptsEnabled = false; }
inline void interrupts() {
  sim::board.interruptsEnabled = true;
  if (sim::board.pendingEdge) {
    sim::board.pendingEdge = false;
    if (sim::board.isr) sim::board.isr();
  }
}
inline void cli() { noInterrupts(); }
inline void sei() { interrupts(); }

inline unsigned long millis() { return static_cast<unsigned long>(static_cast<uint32_t>(sim::board.countedMicros / 1000)); }
inline void delay(unsigned long ms) { sim::advance(ms); }

inline void pinMode(uint8_t pin, uint8_t mode) { sim::board.pinModes[pin] = mode; }
inline void digitalWrite(uint8_t pin, uint8_t level) { sim::board.pinLevel[pin] = level; }
inline int digitalRead(uint8_t pin) { return sim::board.pinLevel[pin]; }
inline int digitalPinToInterrupt(int pin) { return pin - 2; }
inline void attachInterrupt(int, void (*handler)(), int) { sim::board.isr = handler; }

class Print {
 public:
  virtual ~Print() {}
  virtual void emit(const std::string& text) = 0;
  void print(const __FlashStringHelper* text) { emit(reinterpret_cast<const char*>(text)); }
  void print(const char* text) { emit(text); }
  void print(int value) { emit(std::to_string(value)); }
  void print(unsigned int value) { emit(std::to_string(value)); }
  void print(unsigned long value) { emit(std::to_string(value)); }
  void print(double value, int digits = 2) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%.*f", digits, value);
    emit(buffer);
  }
  template <typename T>
  void println(T value) {
    print(value);
    emit("\n");
  }
};

class FakeSerial : public Print {
 public:
  std::string output;
  std::string input;       // what the user typed in the serial monitor
  std::string typedLater;  // typed only once the sketch is waiting with nothing left to read
  explicit operator bool() const { return true; }
  void begin(unsigned long) {}
  void flush() {}
  int available() {
    if (!input.empty()) return static_cast<int>(input.size());
    if (_drained) input.swap(typedLater);
    _drained = input.empty();
    if (++_starved > 1000000) throw std::runtime_error("sketch waits forever for serial input");
    return 0;
  }
  int read() {
    if (input.empty()) return -1;
    const char c = input[0];
    input.erase(0, 1);
    _starved = 0;
    return c;
  }
  void emit(const std::string& text) override { output += text; }

 private:
  long _starved = 0;
  bool _drained = false;  // true once the sketch has seen an empty buffer
};
inline FakeSerial Serial;

inline bool isAlphaNumeric(int c) { return std::isalnum(c) != 0; }
