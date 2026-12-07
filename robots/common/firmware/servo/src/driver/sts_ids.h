#pragma once

// 버스에 물린 Feetech STS 계열 서보의 ID를 찾고 바꾼다. 조립 전에 서보마다 ID를 정할 때 쓴다.
// ID는 서보의 EEPROM에 남는다. 출하 때는 모두 1이고, ID가 같은 서보가 둘 이상 물린 채로 바꾸면
// 모두 같은 새 ID로 바뀐다. 그래서 바꿀 ID를 가진 서보는 버스에 하나만 둔다.
// 결과와 실패 이유는 시리얼로 출력한다. 명령마다 서보의 응답을 받거나 시간이 다 될 때까지 막는다.

#include <stdint.h>

#include "io/sts_bus.h"

namespace sts {

// ID 0~253에 모델 번호 읽기를 보내, 응답한 ID의 모델 번호와 현재 위치를 출력한다. 응답한 ID 수를 돌려준다.
// 응답이 깨진 ID(같은 ID 서보가 둘 이상일 수 있다)도 출력하고 센다.
// 응답 없는 ID마다 응답 대기 시간(약 1ms)이 걸려 모두 약 0.3초 걸린다
int scanIds(StsBus& bus);

// 서보 ID를 from에서 to로 바꿔 EEPROM에 남긴다. 바꾼 것을 새 ID로 읽어 확인하면 true.
// from이 응답하지 않거나 to를 이미 쓰는 서보가 있으면 바꾸지 않는다
bool changeId(StsBus& bus, uint32_t from, uint32_t to);

}  // namespace sts
