#pragma once

// 노드 UDP 소켓. 데이터그램을 받아 검사·디코딩하고 유효한 패킷만 넘긴다.

#include <IPAddress.h>

#include "node_packet.h"
#include "wifi_link.h"

struct RxPacket {
  Envelope envelope;
  IPAddress remoteIp;  // 보낸 쪽 (State·Ack 회신 주소는 아직 정하지 않았다)
  uint16_t remotePort;
};

class NodeUdp {
 public:
  explicit NodeUdp(const WifiLink& wifi) : wifi_(wifi) {}
  ~NodeUdp();

  // 복사하면 두 객체가 같은 소켓을 쥐고 각자 닫게 된다
  NodeUdp(const NodeUdp&) = delete;
  NodeUdp& operator=(const NodeUdp&) = delete;

  // port에 UDP 소켓을 연다. wifi.begin() 이후에 호출한다 (연결 전이어도 된다).
  // 소켓은 모든 주소(INADDR_ANY)에 묶으므로 재접속·IP 변경 뒤에도 다시 열지 않고 그대로 쓴다.
  // 다시 부르면 이전 소켓을 닫고 새로 연다
  bool begin(uint16_t port, uint32_t robotId);

  // 대기 중인 데이터그램을 읽어 유효한 패킷 하나를 out에 채운다.
  // 무효한 데이터그램은 버리고 다음 것을 본다. 대기 중인 것이 없으면 false
  bool receive(RxPacket& out);

  // 결과별 누적 데이터그램 수 (kOk = 넘긴 패킷)
  uint32_t count(DecodeResult result) const { return counts_[size_t(result)]; }

 private:
  void closeSocket();

  const WifiLink& wifi_;
  int fd_ = -1;
  uint32_t robotId_ = 0;
  uint8_t buf_[kMaxDatagramSize + 1];  // +1: 최대 길이를 넘는 데이터그램을 알아보기 위함
  uint32_t counts_[size_t(DecodeResult::kCount)] = {};
};
