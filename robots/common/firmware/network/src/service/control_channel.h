#pragma once

// 제어 채널: 노드 UDP 프로토콜(protocol/node-udp)로 제어 서버와 주고받는다.
// 설정 파일의 [node]·[control] 섹션을 쓴다. 받은 데이터그램을 검사·디코딩해 유효한 패킷만 넘긴다.
// WiFi 연결(WifiLink)은 이 채널이 갖고 관리한다. 쓰는 쪽은 ControlChannel만 안다.

#include <IPAddress.h>

#include "device_config.h"
#include "driver/node_packet.h"
#include "io/wifi_link.h"

struct RxPacket {
  Envelope envelope;
  IPAddress remoteIp;  // 보낸 쪽 (State·Ack 회신 주소는 아직 정하지 않았다)
  uint16_t remotePort;
};

class ControlChannel {
 public:
  explicit ControlChannel(DeviceConfig& config) : config_(config), wifi_(config) {}
  ~ControlChannel();

  // 복사하면 두 객체가 같은 소켓을 쥐고 각자 닫게 된다
  ControlChannel(const ControlChannel&) = delete;
  ControlChannel& operator=(const ControlChannel&) = delete;

  // WiFi를 시작시키고(처음 한 번), 설정의 포트에 UDP 소켓을 연다. 연결은 기다리지 않는다.
  // 소켓은 모든 주소(INADDR_ANY)에 묶으므로 재접속·IP 변경 뒤에도 다시 열지 않고 그대로 쓴다.
  // 설정이 없거나 틀리면 false. 다시 부르면 이전 소켓을 닫고 새로 연다
  bool begin();

  // 대기 중인 데이터그램을 읽어 유효한 패킷 하나를 out에 채운다.
  // 무효한 데이터그램은 버리고 다음 것을 본다. 대기 중인 것이 없으면 false
  bool receive(RxPacket& out);

  // 결과별 누적 데이터그램 수 (kOk = 넘긴 패킷)
  uint32_t count(DecodeResult result) const { return counts_[size_t(result)]; }

 private:
  void closeSocket();

  const DeviceConfig& config_;
  WifiLink wifi_;
  int fd_ = -1;
  uint32_t robotId_ = 0;
  uint8_t buf_[kMaxDatagramSize + 1];  // +1: 최대 길이를 넘는 데이터그램을 알아보기 위함
  uint32_t counts_[size_t(DecodeResult::kCount)] = {};
};
