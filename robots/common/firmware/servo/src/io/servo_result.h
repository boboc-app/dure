#pragma once

// 서보와 주고받은 명령 하나의 결과. 버스(io)가 만들고, 드라이버(PositionServo)를 거쳐 위로 그대로 올라간다.
// 아두이노에 의존하지 않는다.

#include <stdint.h>

enum class ServoResult : uint8_t {
  kOk = 0,
  kTimeout,     // 응답 없음
  kCorrupt,     // 깨진 응답만 받음 (체크섬·길이 오류)
  kBadRequest,  // 인자가 틀려 보내지 않음 (설정 없음, 범위 밖 등)
  kCount,
};

inline const char* servoResultName(ServoResult result) {
  switch (result) {
    case ServoResult::kOk: return "ok";
    case ServoResult::kTimeout: return "timeout";
    case ServoResult::kCorrupt: return "corrupt";
    case ServoResult::kBadRequest: return "bad_request";
    default: return "?";
  }
}
