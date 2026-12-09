# 연속 목표값. protocol/node-udp의 StreamSetpoint를 그대로 옮긴다. 원격조작처럼 주기적으로 발행한다.
# 관절 수는 배열 길이이고, 그 로봇 노드의 관절 수와 같아야 한다 (다르면 로봇 노드가 무시한다).

float32[] targets           # 관절별 절대 목표 위치 [rad]
uint32 duration_ms          # 지금 위치에서 목표까지 보간하는 시간. 발행 주기의 약 1.5배로 준다
