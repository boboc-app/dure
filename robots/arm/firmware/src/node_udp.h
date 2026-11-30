#pragma once

// 노드 UDP 소켓. 데이터그램을 받아 검사·디코딩하고 유효한 패킷만 넘긴다. 로봇 종류와 무관하다.

#include <IPAddress.h>

#include "node_packet.h"

struct RxPacket {
  Envelope envelope;
  IPAddress remoteIp;  // 보낸 쪽 (State·Ack 회신 주소는 아직 정하지 않았다)
  uint16_t remotePort;
};

class NodeUdp {
 public:
  // port에 UDP 소켓을 연다. WiFi.mode() 이후에 호출한다 (WiFi 연결 전이어도 된다)
  bool begin(uint16_t port, uint32_t robotId);

  // 대기 중인 데이터그램을 읽어 유효한 패킷 하나를 out에 채운다.
  // 무효한 데이터그램은 버리고 다음 것을 본다. 대기 중인 것이 없으면 false
  bool receive(RxPacket& out);

  // 결과별 누적 데이터그램 수 (kOk = 넘긴 패킷)
  uint32_t count(DecodeResult result) const { return counts_[size_t(result)]; }

 private:
  int fd_ = -1;
  uint32_t robotId_ = 0;
  uint8_t buf_[kMaxDatagramSize + 1];  // +1: 최대 길이를 넘는 데이터그램을 알아보기 위함
  uint32_t counts_[size_t(DecodeResult::kCount)] = {};
};
