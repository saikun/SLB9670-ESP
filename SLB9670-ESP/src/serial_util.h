#pragma once

#include <Arduino.h>

inline void printHex(const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; ++i) Serial.printf("%02X ", data[i]);
}

// 16 bytes per line, each line prefixed with indent and the offset.
inline void hexDump(const uint8_t* data, size_t len, const char* indent = "  ") {
  for (size_t off = 0; off < len; off += 16) {
    Serial.printf("%s%04X: ", indent, static_cast<unsigned>(off));
    printHex(data + off, len - off < 16 ? len - off : 16);
    Serial.println();
  }
}
