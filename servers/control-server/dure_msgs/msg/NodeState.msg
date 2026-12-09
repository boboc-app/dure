# 로봇 노드 하나의 상태. protocol/node-udp의 State를 그대로 옮긴다.
# 관절 수는 배열 길이다. 상수의 값은 node.proto의 enum과 같다 (dure_node_link를 빌드할 때 확인한다).

std_msgs/Header header      # stamp = 제어 서버가 받은 시각
uint32 robot_id             # Envelope.robot_id (로봇 노드의 번호)
uint64 node_timestamp_us    # Envelope.timestamp_us (로봇 노드 부팅 후 경과 시간)

uint8 SAFETY_STATE_UNSPECIFIED = 0
uint8 SAFETY_STATE_IDLE = 1         # 부팅 후 첫 명령 대기 (움직이지 않음)
uint8 SAFETY_STATE_ACTIVE = 2       # 정상 동작
uint8 SAFETY_STATE_TIMEOUT = 3      # 명령·하트비트 끊김. 현재 위치 유지
uint8 SAFETY_STATE_ESTOP = 4        # 비상정지 고정
uint8 SAFETY_STATE_FAULT = 5        # 서보 과부하·과열 등으로 정지
uint8 safety_state

uint32 cmd_id                       # 추적 중인 MoveTo (0 = 없음)

uint8 CMD_STATUS_UNSPECIFIED = 0    # 추적 중인 명령 없음
uint8 CMD_STATUS_RUNNING = 1
uint8 CMD_STATUS_DONE = 2
uint8 CMD_STATUS_FAILED = 3
uint8 CMD_STATUS_PREEMPTED = 4      # 다른 명령이 대체함
uint8 cmd_status

float32[] positions                 # 실제 위치 [rad]
float32[] loads                     # 부하 비율 (-1.0 ~ 1.0)
uint32[] temps_c                    # 온도 [섭씨]
uint32[] servo_errors               # 서보별 에러 비트
