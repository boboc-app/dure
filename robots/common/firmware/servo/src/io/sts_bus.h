#pragma once

// Feetech STS 시리즈 서보 버스. 반이중 UART 하나에 서보가 ID로 물린다. 패킷 형식은 sts_packet.h.
// 서보 어댑터 보드가 UART의 TX·RX를 서보 신호선 하나로 합친다고 본다 (Waveshare Bus Servo Adapter (A) 등).
// 그 어댑터는 송신하는 동안 RX를 막아 에코가 없지만, 보낸 바이트를 RX로 되돌려 주는 어댑터를 써도
// 되도록 에코는 건너뛴다.
// 명령마다 서보의 응답을 받거나 시간이 다 될 때까지 막는다 (최대 약 1ms).

#include <HardwareSerial.h>

#include "io/servo_result.h"
#include "io/sts_packet.h"

// 서보의 응답 결과 (결과 코드는 드라이버를 거쳐 위로 그대로 올라간다)
struct ServoReply {
  ServoResult result;
  uint8_t status;  // 응답의 상태 비트 (driver/sts_registers.h). kOk일 때만 의미가 있다
};

class StsBus {
 public:
  explicit StsBus(HardwareSerial& serial) : serial_(serial) {}

  StsBus(const StsBus&) = delete;
  StsBus& operator=(const StsBus&) = delete;

  void begin(uint32_t baud, int8_t rxPin, int8_t txPin);

  // 서보에서 address부터 length바이트를 읽는다. kOk가 아니면 data는 건드리지 않는다
  ServoReply read(uint8_t id, uint8_t address, uint8_t* data, uint8_t length);

  // 서보의 address부터 length바이트를 쓰고 응답(적용 확인)을 기다린다
  ServoReply write(uint8_t id, uint8_t address, const uint8_t* data, uint8_t length);

  // 결과별 누적 명령 수
  uint32_t count(ServoResult result) const { return counts_[size_t(result)]; }

 private:
  void send();
  bool readByte(uint32_t deadlineUs, uint8_t& out);
  bool receiveFrame(uint32_t deadlineUs, bool& sawCorrupt);
  ServoReply receiveReply(uint8_t id, uint8_t length, uint8_t* data);
  ServoReply record(ServoResult result, uint8_t status = 0);

  HardwareSerial& serial_;
  uint32_t byteTimeUs_ = 10;

  uint8_t tx_[sts::kMaxPacketSize];
  size_t txSize_ = 0;

  sts::FrameParser parser_;
  uint8_t rx_[sts::kMaxPacketSize];
  size_t rxPos_ = 0;
  size_t rxSize_ = 0;

  uint32_t counts_[size_t(ServoResult::kCount)] = {};
};
