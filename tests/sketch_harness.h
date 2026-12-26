// Runs the real sketch (fluxoino.ino) on the simulated board declared in fakes/.
#pragma once

#include <gtest/gtest.h>

#include SKETCH_FILE

constexpr int kValvePin = 4;
constexpr double kPulsesPerLiter = 450;

inline void setFlow(double litersPerMinute) { sim::board.pulsesPerSecond = litersPerMinute * kPulsesPerLiter / 60; }

// Power-on. The EEPROM content survives, everything else starts from scratch.
inline void powerOn() {
  const double flow = sim::board.pulsesPerSecond;
  sim::board = sim::Board();
  sim::board.pulsesPerSecond = flow;
  Serial.output.clear();
  LiquidCrystal::longestLine = 0;
  setup();
}

inline void runFor(double seconds) {
  const uint64_t end = sim::board.realMicros + static_cast<uint64_t>(seconds * 1e6);
  while (sim::board.realMicros < end) {
    loop();
    sim::advance(1);  // cost of one pass
  }
}

inline bool valveIsClosed() { return sim::board.pinLevel[kValvePin] == HIGH; }
