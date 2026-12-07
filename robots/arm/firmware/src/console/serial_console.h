#pragma once

// 시리얼 모니터에서 명령을 한 줄씩 받는다. 펌웨어마다 있는 main(로봇팔 노드, 서보 ID 설정)이 같이 쓴다.
// 장치를 다루는 계층(io·driver·service) 밖의 main 쪽 코드다.
// 줄 끝은 CR, LF, CRLF 어느 것이든 된다. 받은 줄은 "> ..."로 되돌려 출력한다
// (시리얼 모니터는 보통 입력을 보여 주지 않는다). 너무 긴 줄은 버리고 그렇다고 출력한다.

#include <stddef.h>
#include <stdint.h>

class SerialConsole {
 public:
  // 들어와 있는 바이트를 읽는다. 줄 하나가 끝났으면 그 줄을 돌려주고, 아니면 nullptr. 빈 줄은 건너뛴다.
  // 돌려준 줄은 다음 poll 전까지 유효하고 고쳐 써도 된다 (strtok 등).
  // 줄 뒤에 남은 바이트는 다음 poll이 읽으므로 nullptr가 나올 때까지 부른다
  char* poll();

 private:
  static constexpr size_t kMaxLength = 63;

  char line_[kMaxLength + 1];
  size_t length_ = 0;
  bool tooLong_ = false;
};

// 부호 없는 10진 정수. 너무 큰 수는 strtoul이 ULONG_MAX(ESP32에서 UINT32_MAX)로 돌려준다
bool parseUint(const char* text, uint32_t& out);
