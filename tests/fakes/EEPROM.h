#pragma once

#include <Arduino.h>

class FakeEEPROM {
 public:
  uint8_t cell[1024];
  int writes = 0;
  FakeEEPROM() { erase(); }
  void erase() {
    std::memset(cell, 0xFF, sizeof(cell));
    writes = 0;
  }
  uint8_t read(int address) { return cell[address]; }
  void update(int address, uint8_t value) {
    if (cell[address] == value) return;
    cell[address] = value;
    writes++;
  }
};
inline FakeEEPROM EEPROM;
