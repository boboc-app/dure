# robots

로봇 종류별 코드를 모으는 곳. 서버(`servers/`)는 여기 있는 로봇 종류를 몰라도 동작해야 한다.

| 디렉토리 | 내용 |
|---|---|
| [`common/`](common/) | 펌웨어 공통: 노드 UDP 패킷 코덱, CRC-32, Feetech STS 서보 드라이버 |
| [`arm/`](arm/) | SO-101 기반 로봇팔: 펌웨어, 설정, (이후) ROS 패키지 |

새 종류(예: `car/`)를 붙일 때는 같은 구조(`firmware/`, `config/`, `ros/`)로 만들고, 그때 `arm/`과의 공통점을 `common/`으로 뽑는다.
