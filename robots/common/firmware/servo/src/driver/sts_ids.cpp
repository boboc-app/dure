#include "driver/sts_ids.h"

#include <Arduino.h>

#include "driver/sts_registers.h"

namespace {

// ID를 쓴 뒤 새 ID로 읽어 볼 때까지 기다리는 시간과 확인 횟수.
// 서보가 EEPROM에 저장하는 동안은 응답하지 않을 수 있다 (임시값. 저장 시간은 자료에 없다)
constexpr uint32_t kSaveWaitMs = 10;
constexpr int kVerifyTries = 5;

constexpr const char* kDuplicateHint = ". 같은 ID 서보가 둘 이상 물렸을 수 있다";

ServoResult readModel(StsBus& bus, uint8_t id, uint16_t& model) {
  uint8_t data[2];
  const ServoResult result = bus.read(id, sts::reg::kModelNumber, data, sizeof(data)).result;
  if (result == ServoResult::kOk) model = sts::readU16(data);
  return result;
}

// 모델 번호와 현재 위치를 읽는다. ID가 같은 서보가 둘이면 모델 번호 응답은 똑같아 겹쳐도 멀쩡해 보일 수
// 있지만, 위치는 서보마다 달라 겹치면 깨지기 쉽다. 그래서 위치까지 읽어야 서보 하나가 응답한 것으로 본다
ServoResult probe(StsBus& bus, uint8_t id, uint16_t& model, int32_t& position) {
  const ServoResult result = readModel(bus, id, model);
  if (result != ServoResult::kOk) return result;
  uint8_t data[2];
  const ServoReply reply = bus.read(id, sts::reg::kPresentPosition, data, sizeof(data));
  if (reply.result == ServoResult::kOk) position = sts::decodeSignMagnitude(sts::readU16(data), 15);
  return reply.result;
}

ServoResult writeByte(StsBus& bus, uint8_t id, uint8_t address, uint8_t value) {
  return bus.write(id, address, &value, 1).result;
}

}  // namespace

namespace sts {

int scanIds(StsBus& bus) {
  int found = 0;
  for (unsigned id = 0; id <= kMaxId; ++id) {
    uint16_t model = 0;
    int32_t position = 0;
    const ServoResult result = probe(bus, uint8_t(id), model, position);
    if (result == ServoResult::kOk) {
      Serial.printf("[servo] id=%u: 모델 번호 %u, 위치 %ld\n", id, unsigned(model), long(position));
    } else if (result == ServoResult::kCorrupt) {
      Serial.printf("[servo] id=%u: 응답이 깨졌다%s\n", id, kDuplicateHint);
    } else {
      continue;
    }
    ++found;
  }
  if (found == 0) {
    Serial.printf("[servo] ID 0~%u 중 응답한 서보가 없다. 배선·전원을 확인한다\n", unsigned(kMaxId));
  } else {
    Serial.printf("[servo] ID 0~%u 중 %d개가 응답했다\n", unsigned(kMaxId), found);
  }
  return found;
}

bool changeId(StsBus& bus, uint32_t from, uint32_t to) {
  if (from > kMaxId || to > kMaxId || from == to) {
    Serial.printf("[servo] ID를 바꾸지 않았다: 0~%u의 서로 다른 두 ID가 필요하다\n", unsigned(kMaxId));
    return false;
  }
  const uint8_t oldId = uint8_t(from);
  const uint8_t newId = uint8_t(to);

  uint16_t model = 0;
  int32_t position = 0;
  ServoResult result = probe(bus, oldId, model, position);
  if (result == ServoResult::kCorrupt) {
    Serial.printf("[servo] ID를 바꾸지 않았다: id=%u 응답이 깨졌다%s\n", unsigned(oldId), kDuplicateHint);
    return false;
  }
  if (result != ServoResult::kOk) {
    Serial.printf("[servo] ID를 바꾸지 않았다: id=%u 응답 없음 (%s)\n", unsigned(oldId), servoResultName(result));
    return false;
  }
  result = readModel(bus, newId, model);
  if (result != ServoResult::kTimeout) {
    Serial.printf("[servo] ID를 바꾸지 않았다: 새 ID를 이미 쓰는 서보가 있다 (id=%u, %s)\n", unsigned(newId),
                  servoResultName(result));
    return false;
  }

  result = writeByte(bus, oldId, reg::kLock, 0);
  if (result != ServoResult::kOk) {
    Serial.printf("[servo] ID를 바꾸지 않았다: id=%u의 EEPROM 잠금을 풀지 못했다 (%s)\n", unsigned(oldId),
                  servoResultName(result));
    return false;
  }

  // 이 쓰기의 응답이 옛 ID로 올지 새 ID로 올지 자료에 없다. 응답은 보지 않고 새 ID로 읽어 확인한다
  writeByte(bus, oldId, reg::kId, newId);
  bool changed = false;
  for (int i = 0; i < kVerifyTries && !changed; ++i) {
    delay(kSaveWaitMs);
    changed = readModel(bus, newId, model) == ServoResult::kOk;
  }
  if (!changed) {
    // 옛 ID로 다시 잠근다. 잠그지 못해도 잠금은 서보 전원을 다시 넣으면 걸린다
    if (writeByte(bus, oldId, reg::kLock, 1) == ServoResult::kOk) {
      Serial.printf("[servo] ID를 바꾸지 못했다: 옛 ID(%u) 그대로다\n", unsigned(oldId));
    } else {
      Serial.printf("[servo] ID를 바꾸지 못했다: id=%u, %u 모두 응답하지 않는다. 전원을 다시 넣고 scan으로 확인한다\n",
                    unsigned(oldId), unsigned(newId));
    }
    return false;
  }

  if (writeByte(bus, newId, reg::kLock, 1) != ServoResult::kOk) {
    Serial.printf("[servo] id=%u: EEPROM을 다시 잠그지 못했다. 전원을 다시 넣으면 잠긴다\n", unsigned(newId));
  }
  Serial.printf("[servo] ID를 바꿨다: %u → %u. 서보 전원을 다시 넣은 뒤 scan으로 남았는지 확인한다\n",
                unsigned(oldId), unsigned(newId));
  return true;
}

}  // namespace sts
