// Writes fixed point numbers as text without the floating point library.
#pragma once

#include <stdint.h>

constexpr uint8_t DECIMAL_TEXT_SIZE = 8;  // "6553.5" with some slack, null terminator included

// formatDecimal(text, 123, 1) -> "12.3". Returns text.
inline char* formatDecimal(char (&text)[DECIMAL_TEXT_SIZE], uint16_t value, uint8_t decimals) {
  char reversed[DECIMAL_TEXT_SIZE];
  uint8_t length = 0;
  do {
    if (length == decimals && decimals > 0) reversed[length++] = '.';
    reversed[length++] = '0' + value % 10;
    value /= 10;
  } while (value > 0 || length <= decimals + 1);

  for (uint8_t i = 0; i < length; i++) text[i] = reversed[length - 1 - i];
  text[length] = '\0';
  return text;
}
