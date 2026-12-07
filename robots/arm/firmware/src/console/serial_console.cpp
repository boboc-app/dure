#include "console/serial_console.h"

#include <Arduino.h>
#include <stdlib.h>

char* SerialConsole::poll() {
  while (Serial.available() > 0) {
    const char c = char(Serial.read());
    if (c != '\r' && c != '\n') {
      if (length_ < kMaxLength) {
        line_[length_++] = c;
      } else {
        tooLong_ = true;
      }
      continue;
    }

    line_[length_] = '\0';
    const bool complete = length_ > 0 && !tooLong_;
    if (tooLong_) Serial.printf("[cmd] %u자를 넘는 줄은 버린다\n", unsigned(kMaxLength));
    length_ = 0;
    tooLong_ = false;
    if (complete) {
      Serial.printf("> %s\n", line_);
      return line_;
    }
  }
  return nullptr;
}

bool parseUint(const char* text, uint32_t& out) {
  if (*text < '0' || *text > '9') return false;  // strtoul은 부호를 받아들인다
  char* end = nullptr;
  const unsigned long value = strtoul(text, &end, 10);
  if (*end != '\0') return false;
  out = uint32_t(value);
  return true;
}
