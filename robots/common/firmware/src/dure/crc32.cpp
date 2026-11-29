#include "dure/crc32.h"

namespace dure {

uint32_t crc32(const uint8_t* data, size_t len) {
  // 비트 단위 계산. 223바이트 이하 패킷이라 테이블 없이도 충분히 빠르다.
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
  }
  return crc ^ 0xFFFFFFFFu;
}

}  // namespace dure
