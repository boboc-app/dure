# 로봇 노드 1대의 상태. protocol/node-udp 의 State를 그대로 옮긴다.
# 로봇 종류와 무관: 관절 수는 배열 길이로 알 수 있다.

std_msgs/Header header        # stamp = 제어 서버가 받은 시각

uint32 robot_id
uint64 node_timestamp_us      # 노드 시각 (부팅 후 경과 시간)
bool link_alive               # 최근 State 수신 여부

uint8 safety_state
uint8 SAFETY_STATE_UNSPECIFIED = 0
uint8 SAFETY_STATE_IDLE        = 1
uint8 SAFETY_STATE_ACTIVE      = 2
uint8 SAFETY_STATE_TIMEOUT     = 3
uint8 SAFETY_STATE_ESTOP       = 4
uint8 SAFETY_STATE_FAULT       = 5

uint32 cmd_id                 # 추적 중인 MoveTo (0 = 없음)
uint8 cmd_status
uint8 CMD_STATUS_UNSPECIFIED = 0
uint8 CMD_STATUS_RUNNING     = 1
uint8 CMD_STATUS_DONE        = 2
uint8 CMD_STATUS_FAILED      = 3
uint8 CMD_STATUS_PREEMPTED   = 4

float32[] positions           # [rad]
float32[] loads               # -1.0 ~ 1.0
uint32[] temps_c
uint32[] servo_errors
