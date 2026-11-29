#pragma once
// 표준 CRC-32 (zlib.crc32와 같음): reflected, poly 0xEDB88320, init/xorout 0xFFFFFFFF

#include <cstddef>
#include <cstdint>

namespace dure {

uint32_t crc32(const uint8_t* data, size_t len);

}  // namespace dure
