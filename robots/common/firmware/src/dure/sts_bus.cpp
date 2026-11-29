#include "dure/sts_bus.h"

namespace dure {
namespace sts {

uint8_t checksum(uint8_t id, uint8_t len, uint8_t inst, const uint8_t* params, size_t n) {
  uint32_t sum = static_cast<uint32_t>(id) + len + inst;
  for (size_t i = 0; i < n; ++i) sum += params[i];
  return static_cast<uint8_t>(~sum);
}

int16_t decodeSignMagnitude(uint16_t raw, uint8_t sign_bit) {
  const uint16_t sign = static_cast<uint16_t>(1u << sign_bit);
  const int16_t magnitude = static_cast<int16_t>(raw & (sign - 1u));
  return (raw & sign) ? static_cast<int16_t>(-magnitude) : magnitude;
}

}  // namespace sts

void StsBus::sendPacket(uint8_t id, uint8_t inst, const uint8_t* params, size_t n) {
  uint8_t buf[sts::kMaxParams + 6];
  if (n > sts::kMaxParams) return;
  const uint8_t len = static_cast<uint8_t>(n + 2);
  buf[0] = 0xFF;
  buf[1] = 0xFF;
  buf[2] = id;
  buf[3] = len;
  buf[4] = inst;
  for (size_t i = 0; i < n; ++i) buf[5 + i] = params[i];
  buf[5 + n] = sts::checksum(id, len, inst, params, n);

  io_.discardInput();
  io_.write(buf, n + 6);
  if (echo_) {
    uint8_t sink[sts::kMaxParams + 6];
    io_.read(sink, n + 6, timeout_us_);
  }
}

bool StsBus::readStatus(uint8_t id, uint8_t* params, size_t n, uint8_t* error) {
  // FF FF ID LEN ERR PARAM... CHECKSUM
  uint8_t head[5];
  if (!io_.read(head, sizeof(head), timeout_us_)) return false;
  if (head[0] != 0xFF || head[1] != 0xFF || head[2] != id || head[3] != n + 2) return false;

  uint8_t tail[sts::kMaxParams + 1];
  if (n > sts::kMaxParams || !io_.read(tail, n + 1, timeout_us_)) return false;
  // 상태 패킷에서는 INST 자리에 ERR가 온다
  if (sts::checksum(head[2], head[3], head[4], tail, n) != tail[n]) return false;

  for (size_t i = 0; i < n; ++i) params[i] = tail[i];
  if (error) *error = head[4];
  return true;
}

bool StsBus::write(uint8_t id, uint8_t addr, const uint8_t* data, size_t n) {
  uint8_t params[sts::kMaxParams];
  if (n + 1 > sts::kMaxParams) return false;
  params[0] = addr;
  for (size_t i = 0; i < n; ++i) params[1 + i] = data[i];
  sendPacket(id, sts::kInstWrite, params, n + 1);
  if (id == sts::kBroadcastId) return true;
  uint8_t error = 0;
  return readStatus(id, nullptr, 0, &error);
}

bool StsBus::read(uint8_t id, uint8_t addr, uint8_t* data, size_t n, uint8_t* error) {
  const uint8_t params[2] = {addr, static_cast<uint8_t>(n)};
  sendPacket(id, sts::kInstRead, params, sizeof(params));
  return readStatus(id, data, n, error);
}

bool StsBus::ping(uint8_t id) {
  sendPacket(id, sts::kInstPing, nullptr, 0);
  uint8_t error = 0;
  return readStatus(id, nullptr, 0, &error);
}

bool StsBus::setTorque(uint8_t id, bool on) {
  const uint8_t v = on ? 1 : 0;
  return write(id, sts::kRegTorqueEnable, &v, 1);
}

bool StsBus::writeGoalPosition(uint8_t id, uint16_t raw) {
  const uint8_t data[2] = {static_cast<uint8_t>(raw), static_cast<uint8_t>(raw >> 8)};
  return write(id, sts::kRegGoalPosition, data, sizeof(data));
}

void StsBus::syncWriteGoalPositions(const uint8_t* ids, const uint16_t* raw, size_t n) {
  // PARAM = 시작 주소, 서보당 데이터 길이, [ID, 데이터...] × n
  uint8_t params[sts::kMaxParams];
  if (2 + n * 3 > sts::kMaxParams) return;
  params[0] = sts::kRegGoalPosition;
  params[1] = 2;
  for (size_t i = 0; i < n; ++i) {
    params[2 + i * 3] = ids[i];
    params[3 + i * 3] = static_cast<uint8_t>(raw[i]);
    params[4 + i * 3] = static_cast<uint8_t>(raw[i] >> 8);
  }
  sendPacket(sts::kBroadcastId, sts::kInstSyncWrite, params, 2 + n * 3);
}

bool StsBus::readFeedback(uint8_t id, ServoFeedback* out) {
  // 56~63: 위치(2) 속도(2) 부하(2) 전압(1) 온도(1)
  uint8_t d[8];
  uint8_t error = 0;
  if (!read(id, sts::kRegPresentPosition, d, sizeof(d), &error)) return false;
  const uint16_t pos = static_cast<uint16_t>(d[0] | (d[1] << 8));
  const uint16_t load = static_cast<uint16_t>(d[4] | (d[5] << 8));
  out->position = sts::decodeSignMagnitude(pos, 15);
  out->load = sts::decodeSignMagnitude(load, 10);
  out->temperature_c = d[7];
  out->error = error;
  return true;
}

}  // namespace dure
