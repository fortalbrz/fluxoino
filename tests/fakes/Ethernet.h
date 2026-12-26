#pragma once

#include <Arduino.h>

struct IPAddress {
  IPAddress(int, int, int, int) {}
  operator const char*() const { return "192.168.68.200"; }
};
class EthernetClient {};
class EthernetServer {
 public:
  explicit EthernetServer(int) {}
  void begin() {}
};
enum EthernetHardwareStatus { EthernetNoHardware, EthernetENC28J60 = 10 };
enum EthernetLinkStatus { Unknown, LinkON, LinkOFF };
class FakeEthernet {
 public:
  template <typename... Args>
  int begin(Args...) { return 1; }
  int maintain() { return 0; }
  EthernetHardwareStatus hardwareStatus() { return EthernetENC28J60; }
  EthernetLinkStatus linkStatus() { return LinkON; }
  IPAddress localIP() { return IPAddress(192, 168, 68, 200); }
};
inline FakeEthernet Ethernet;
