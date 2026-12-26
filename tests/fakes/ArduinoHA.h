// Host-side stand-in for ArduinoHA 2.1.0. The state handling mirrors the library sources:
//  - publishing only succeeds while connected, and a failed publish leaves the stored state untouched;
//  - every entity republishes its stored state when the MQTT connection is (re)acquired.
#pragma once

#include <Arduino.h>
#include <Ethernet.h>

#include <vector>

namespace sim {
struct Broker {
  bool reachable = true;
  bool connected = false;
  bool restarted = false;                      // the next mqtt.loop() finds the connection lost and reconnects at once
  unsigned long blockMs = 0;                   // how long the next mqtt.loop() blocks (reconnect attempt)
  std::string user, password;                  // credentials given by the sketch
  bool interruptsWereDisabledInLoop = false;   // set if the network stack ever ran without interrupts
};
inline Broker broker;
}  // namespace sim

class HABaseDeviceType {
 public:
  static inline std::vector<HABaseDeviceType*> all;
  const char* id;
  std::string availabilityHistory;  // one char per availability message
  explicit HABaseDeviceType(const char* uniqueId) : id(uniqueId) { all.push_back(this); }
  virtual ~HABaseDeviceType() {}
  virtual void onConnected() {}
  void setName(const char*) {}
  void setIcon(const char*) {}
  void setAvailability(bool online) {
    _online = online;
    availabilityHistory += online ? '1' : '0';
  }
  bool isOnline() const { return _online; }

 private:
  bool _online = false;
};

class HADevice {
 public:
  bool sharedAvailability = false;
  bool lastWill = false;
  HADevice(const byte*, uint16_t) {}
  void setName(const char*) {}
  void setSoftwareVersion(const char*) {}
  bool enableSharedAvailability() { return sharedAvailability = true; }
  void enableLastWill() { lastWill = sharedAvailability; }  // no-op without the shared topic, as in the library
};

class HAMqtt {
 public:
  HAMqtt(EthernetClient&, HADevice&, uint8_t = 6) {}
  bool setBufferSize(uint16_t) { return true; }
  bool begin(IPAddress, const char* user = nullptr, const char* password = nullptr) {
    sim::broker.user = user ? user : "";
    sim::broker.password = password ? password : "";
    return true;
  }
  bool isConnected() const { return sim::broker.connected; }
  void onConnected(void (*callback)()) { _connectedCallback = callback; }
  void loop() {
    if (!sim::board.interruptsEnabled) sim::broker.interruptsWereDisabledInLoop = true;
    if (sim::broker.blockMs) {
      sim::advance(sim::broker.blockMs);
      sim::broker.blockMs = 0;
    }
    const bool was = sim::broker.connected && !sim::broker.restarted;
    sim::broker.restarted = false;
    sim::broker.connected = sim::broker.reachable;
    if (!was && sim::broker.connected) {
      if (_connectedCallback) _connectedCallback();
      for (auto* entity : HABaseDeviceType::all) entity->onConnected();
    }
  }

 private:
  void (*_connectedCallback)() = nullptr;
};

class HASensor : public HABaseDeviceType {
 public:
  std::string deviceClass, stateClass, unit;
  double published = -1;  // last value seen by Home Assistant, -1 = none
  int messages = 0;
  explicit HASensor(const char* uniqueId) : HABaseDeviceType(uniqueId) {}
  void setDeviceClass(const char* value) { deviceClass = value; }
  void setStateClass(const char* value) { stateClass = value; }
  void setUnitOfMeasurement(const char* value) { unit = value; }
  bool setValue(const char* value) {
    if (!sim::broker.connected) return false;
    published = std::stod(value);
    messages++;
    return true;
  }
};

class HASwitch : public HABaseDeviceType {
 public:
  int published = -1;  // last state seen by Home Assistant, -1 = none
  explicit HASwitch(const char* uniqueId) : HABaseDeviceType(uniqueId) {}
  void onCommand(void (*callback)(bool, HASwitch*)) { _callback = callback; }
  void setCurrentState(bool state) { _state = state; }
  bool setState(bool state) {
    if (state == _state) return true;
    if (!sim::broker.connected) return false;
    published = _state = state;
    return true;
  }
  void onConnected() override { published = _state; }
  void command(bool state) { _callback(state, this); }

 private:
  bool _state = false;
  void (*_callback)(bool, HASwitch*) = nullptr;
};

class HAButton : public HABaseDeviceType {
 public:
  explicit HAButton(const char* uniqueId) : HABaseDeviceType(uniqueId) {}
  void onCommand(void (*callback)(HAButton*)) { _callback = callback; }
  void press() { _callback(this); }

 private:
  void (*_callback)(HAButton*) = nullptr;
};
