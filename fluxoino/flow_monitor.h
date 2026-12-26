// Flow estimation and leakage detection. No hardware access, so it can be tested on a PC (see tests/).
//
// Integer maths only: the floating point library would take about 1.5 kB of flash, and the sketch would not fit.
#pragma once

#include <stdint.h>

class FlowMonitor {
 public:
  // pulsesPerLiter: from the sensor datasheet
  // smoothing:      weight of the newest sample in the moving average [0.01 to 1]
  // windowSeconds:  time constant of the leakage average
  // tripFlow:       average flow taken as a leakage [L/min]
  constexpr FlowMonitor(double pulsesPerLiter, double smoothing, double windowSeconds, double tripFlow)
      : _pulseFactor(static_cast<uint32_t>(kUnitsPerLiter / 100.0 * 60000 / pulsesPerLiter + 0.5)),
        _smoothing(static_cast<uint16_t>(smoothing * 256 + 0.5)),
        _windowMs(static_cast<uint32_t>(windowSeconds * 1000)),
        _tripFlow(static_cast<int32_t>(tripFlow * kUnitsPerLiter)),
        _flow(0),
        _averageFlow(0) {}

  // Adds one sample: the pulses counted during the last elapsedMs milliseconds (1000 or more).
  void update(uint16_t pulses, uint32_t elapsedMs) {
    if (elapsedMs == 0) return;
    const uint32_t maxPulses = UINT32_MAX / _pulseFactor;  // about 70 L in a single sample
    const uint32_t counted = pulses < maxPulses ? pulses : maxPulses;
    const int32_t sample = static_cast<int32_t>(counted * _pulseFactor / elapsedMs * 100);

    // moving average: flow += smoothing * (sample - flow), split in two to stay within 32 bits
    const int32_t change = sample - _flow;
    _flow += change / 256 * _smoothing + change % 256 * _smoothing / 256;

    if (_flow < kNoFlow) {
      _averageFlow = 0;  // every tap is closed: there is no leakage
      return;
    }
    const uint32_t samplesPerWindow = (_windowMs + elapsedMs / 2) / elapsedMs;
    _averageFlow += (sample - _averageFlow) / static_cast<int32_t>(samplesPerWindow ? samplesPerWindow : 1);
  }

  void reset() {
    _flow = 0;
    _averageFlow = 0;
  }

  // Smoothed flow [0.1 L/min]
  uint16_t flowDeciLitersPerMinute() const { return (_flow + kUnitsPerLiter / 20) / (kUnitsPerLiter / 10); }

  // Smoothed flow [0.01 m3/h] (1 L/min = 0.06 m3/h)
  uint16_t flowCentiCubicMetersPerHour() const { return (_flow * 3 + kUnitsPerLiter / 4) / (kUnitsPerLiter / 2); }

  bool leakageDetected() const { return _averageFlow >= _tripFlow; }

  // How close the average flow is to the trip level [0.1 %], from 0 to 1000
  uint16_t leakageDeciPercent() const { return leakageDetected() ? 1000 : _averageFlow * 10 / (_tripFlow / 100); }

 private:
  // flows are stored in units of 0.01 mL/min
  static constexpr int32_t kUnitsPerLiter = 100000;
  static constexpr int32_t kNoFlow = kUnitsPerLiter / 100;  // 0.01 L/min

  const uint32_t _pulseFactor;  // one pulse per ms, in units / 100
  const int32_t _smoothing;     // in 1/256
  const uint32_t _windowMs;
  const int32_t _tripFlow;
  int32_t _flow;
  int32_t _averageFlow;
};
