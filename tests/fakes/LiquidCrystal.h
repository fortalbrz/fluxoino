#pragma once

#include <Arduino.h>

class LiquidCrystal : public Print {
 public:
  static inline std::string row[2];
  static inline size_t longestLine = 0;  // widest text ever sent to one row since the last reset
  LiquidCrystal(int, int, int, int, int, int) {}
  void begin(int, int) {}
  void noCursor() {}
  void display() {}
  void noDisplay() {}
  void clear() {
    row[0].clear();
    row[1].clear();
    _y = 0;
  }
  void setCursor(int, int y) { _y = y; }
  void emit(const std::string& text) override {
    row[_y] += text;
    if (row[_y].size() > longestLine) longestLine = row[_y].size();
  }

 private:
  int _y = 0;
};
