# SAPS Robot 프로젝트 진행 상황 및 인수인계 요약 (Handover Summary)
**최종 업데이트**: 2026-11-23 00:05 KST  
**작업 환경**: Jetson Orin Nano (Ubuntu 22.04, ROS 2 Humble, `ROS_DOMAIN_ID=7`), Pico 2 W (RP2350)

---

## 1. 현재까지 완료 및 검증된 작업

### ① 하드웨어 3D 모델 및 URDF 완성
- **베이스 및 그리퍼**: 기어 맞물림, 내부 센서 브래킷 배치, 상단 결합 홀 위치 완벽 정렬.
- **URDF/Xacro 반영**: [saps_robot.xacro](file:///home/a/saps_robot/saps_ws/src/saps_bringup/urdf/saps_robot.xacro)에 수정된 모든 링크/조인트 좌표 및 3D STL 반영 완료.

### ② Pico 2 W (RP2350) micro-ROS 메카넘 로버 펌웨어 완성
- **펌웨어 소스**: `/home/a/saps_robot/pico/pico_microros_rover/`
- **빌드된 최종 바이너리**: [pico_microros_rover.uf2](file:///home/a/saps_robot/pico/pico_microros_rover/build/pico_microros_rover.uf2) (723,968 바이트)
- **주요 구현 및 개선 기능**:
  1. **ROS_DOMAIN_ID=7 하드코딩 반영**: Pico 부팅 시 Agent에게 Domain ID 7로 DDS 참가자 생성을 명시적으로 요청하도록 수정 (`main_rover.cpp`). 일반 터미널(`ROS_DOMAIN_ID=7`)에서 별도 변환 없이 토픽 즉시 감지됨.
  2. **듀얼코어 구동**: Core 1(PS2 비트뱅잉 SPI 조종기 + 5샘플 중간값 필터), Core 0(모터 PID + micro-ROS 통신).
  3. **모터 드라이버 전원 감지 및 자동 복구 (Hot-Plug)**: 12V 스위치가 꺼져 있어도 Pico는 안전 대기하며, 12V가 들어오면 PCA9685(0x60)를 60Hz로 자동 리셋 및 모터 정지 상태로 안전 초기화.
  4. **4채널 엔코더 카운팅**: A상 양쪽 에지 인터럽트(720 ticks/rev), 이전 아두이노 검증 로직과 100% 동일한 극성.
  5. **통신 최적화 (멈칫거림 해결)**: 2초 블로킹 핑 제거, 논블로킹(0ms) 버퍼 폴링으로 `/cmd_vel` 수신 지연 및 모터 끊김 현상 완전 해소.
  6. **페일세이프**: 1000ms 동안 명령 미수신 시 모터 자동 정지.
  7. **실시간 무선 PID 튜닝 기능**:
     - 토픽: `/rover/set_pid_gains` (`geometry_msgs/msg/Vector3`: `x`=Kp, `y`=Ki, `z`=Kf)
     - 주행 중 터미널/rqt에서 즉시 게인 변경 가능 (Pico 재빌드 불필요).

### ③ Jetson Orin Nano 연동 환경 구축
- **ROS 2 환경**: ROS 2 Humble (`~/.bashrc`에 `export ROS_DOMAIN_ID=7` 기본 설정).
- **의존성 설치**: `sudo apt install ros-humble-micro-ros-msgs` 설치 완료.
- **micro-ROS Agent**: `saps_ws/src/micro-ROS-Agent` 네이티브 빌드 완료 (sudo 없이 실행 가능).
- **오도메트리 노드**: [pico_microros_odom_node.py](file:///home/a/saps_robot/saps_ws/src/saps_base/scripts/pico_microros_odom_node.py)
  - `/wheel_ticks` 구독 $\rightarrow$ 메카넘 정기구학 연산 $\rightarrow$ `/odom_raw` (nav_msgs/Odometry) 및 TF 발행.

---

## 2. [추후 수정/캘리브레이션 예정 사항] 로버 오도메트리 & 직진 주행 편향 보정

### ① 오도메트리 좌표계 점검 (`odom_raw`)
- **현상**: 조종기로 직진(X축) 주행 시 RViz/토픽 상에서 Y축 좌표가 증가하는 경향 관찰됨.
- **원인 추정**: [pico_microros_odom_node.py](file:///home/a/saps_robot/saps_ws/src/saps_base/scripts/pico_microros_odom_node.py) 내 메카넘 바퀴 순서(M1:RL, M2:RR, M3:FR, M4:FL) 순서 매핑 또는 정기구학 행렬 부호($\pm$) 확인 필요.
- **추후 점검 방법**: 네 바퀴를 각각 손으로 1바퀴씩 굴리면서 `/wheel_ticks` 인덱스별 증가/감소 부호와 $dx, dy, d\theta$ 계산식을 1:1로 대조하여 캘리브레이션할 예정.

### ② 직진 주행 시 한쪽 쏠림(Drift) 현상 원인 및 해결 아이디어
- **현상**: 모터별 내부 마찰, 기어박스 공차, 전류/토크 차이로 인해 직진 지령 시 일자로 가지 못하고 한쪽으로 치우쳐 주행함.
- **해결 방안 후보**:
  1. **개별 바퀴 트림 계수(Trim / Scale Factor) 적용 [가장 추천 & 간단]**:
     - 개별 PID 12개 변수를 튜닝하는 대신, 각 바퀴 목표 속도에 단순 보정 비율(`trim = [1.0, 0.98, 1.01, 0.99]`)을 곱해주는 방식. 단 1~2개 수치만 미세 조정하면 즉시 일직선 주행 가능.
  2. **개별 모터 PID 게인 분리 (`g_kp[4]`, `g_ki[4]`, `g_kf[4]`)**:
     - Pico 펌웨어에서 4개 모터의 게인을 배열로 독립화하여 마찰이 심한 모터에 $K_p$, $K_f$를 더 부여.
  3. **$K_i$ 적분기 강화 (정상상태 오차 완전 제거)**:
     - $K_i$를 높여 4개 모터의 실제 측정 속도가 목표 속도에 100% 도달하도록 강제. 부하가 큰 모터는 적분기가 알아서 전압(PWM)을 더 밀어주어 속도를 일치시킴.
  4. **IMU Heading-Lock (자세 폐루프 보정) [로보틱스 표준 최고급 솔루션]**:
     - 로봇에 장착된 ICM20948 IMU의 Yaw 각속도($\omega_z$)를 읽어, 직진 중 로봇이 틀어지면 자동으로 반대 방향 보정 회전 속도($-K_{\text{yaw}} \cdot \omega_z$)를 역기구학에 주입하여 나침반처럼 직진 유지.

---

## 3. [다음 단계 우선 작업] 로봇 암(Arm) CAN 통신 및 제어 (`saps_arm_can`)

로버 제어는 기본 동작이 안정화되었으므로, **로봇팔 CAN 제어 단계**로 전환합니다:

### 1) 하드웨어 구성
- **CAN 어댑터**: OpenMoko Geschwister Schneider CAN adapter (CANable v2, USB ID `1d50:606f`, `/dev/ttyUSB1` 또는 `can0`)
- **액추에이터**: 6축 CUI-CAN 모터 + 엔드이펙터 다이내믹셀(Dynamixel) 서보
- **관련 패키지**:
  - [saps_arm_can](file:///home/a/saps_robot/saps_ws/src/saps_arm_can)
  - [dynamixel_hardware_interface](file:///home/a/saps_robot/saps_ws/src/dynamixel_hardware_interface)
  - [arm_params.yaml](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/config/arm_params.yaml)

### 2) 새 대화창에서 진행할 세부 할 일
1. **CAN 네트워크 상태 확인**: `ip link show can0` 또는 `candump can0`로 CANable 어댑터 정상 활성화 및 전송 속도(1Mbps 등) 점검.
2. **6축 모터 ID 스캔 및 통신 패킷 테스트**: 6개 CUI-CAN 모터가 CAN 버스에서 패킷을 정상 응답하는지 확인.
3. **그리퍼 다이내믹셀 인터페이스 점검**: 다이내믹셀 하드웨어 인터페이스 구동 확인.
4. **조인트 제어 및 MoveIt2 연동**: 조인트 각도 지령 송수신 및 RViz 상의 암 모션 제어 연동.

---

## 4. 새 대화창 시작용 명령어 프롬프트

새로운 대화창을 여신 뒤 아래 문장을 그대로 입력하시면 즉시 이어서 시작됩니다:

> **"ROBOT_STATUS_HANDOVER.md 파일 읽고, 3번 항목의 '로봇 암(Arm) CAN 통신 및 제어 (saps_arm_can)' 단계 바로 이어서 진행해줘."**
