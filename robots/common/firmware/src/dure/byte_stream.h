#pragma once
// 서보 버스 등 바이트 스트림 추상화. 하드웨어 없이 테스트하려고 둔다.

#include <cstddef>
#include <cstdint>

namespace dure {

class ByteStream {
 public:
  virtual ~ByteStream() = default;
  // 전송이 끝날 때까지 기다린다 (반이중 버스에서 응답과 겹치지 않도록)
  virtual void write(const uint8_t* data, size_t len) = 0;
  // timeout_us 안에 len바이트를 모두 읽으면 true
  virtual bool read(uint8_t* data, size_t len, uint32_t timeout_us) = 0;
  virtual void discardInput() = 0;
};

}  // namespace dure

#ifdef ARDUINO
#include <Arduino.h>

namespace dure {

class ArduinoByteStream : public ByteStream {
 public:
  explicit ArduinoByteStream(HardwareSerial& serial) : serial_(serial) {}

  void write(const uint8_t* data, size_t len) override {
    serial_.write(data, len);
    serial_.flush();
  }

  bool read(uint8_t* data, size_t len, uint32_t timeout_us) override {
    const uint32_t start = micros();
    size_t got = 0;
    while (got < len) {
      if (serial_.available() > 0) {
        data[got++] = static_cast<uint8_t>(serial_.read());
      } else if (micros() - start > timeout_us) {
        return false;
      }
    }
    return true;
  }

  void discardInput() override {
    while (serial_.available() > 0) serial_.read();
  }

 private:
  HardwareSerial& serial_;
};

}  // namespace dure
#endif  // ARDUINO
