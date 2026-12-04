# MKS SERVO42D/57D 드라이버 트러블슈팅 및 적용된 해결 방법 정리

**대상 하드웨어**: MKS SERVO42D / SERVO57D (CAN User Manual V1.0.9, 500kbps, 11-bit ID 0x01~0x06)  
**어댑터 / 인터페이스**: OpenMoko CANable v2 (`gs_usb`, `can1`)  
**관련 패키지**: `saps_arm_can` ([mks_can_bridge_node.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/mks_can_bridge_node.py), [test_arm_move.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/test_arm_move.py), [arm_params.yaml](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/config/arm_params.yaml))

---

## 1. 펌웨어 / 내부 좌표계 및 제어 로직 문제 (핵심 SW 이슈)

### 1.1 `--disable` 후 수동 자세 변경 시 내부 명령 좌표(`0xF5`)와 엔코더(`0x31`) 불일치
- **증상**:
  1. `--set-zero`로 원점을 잡은 뒤 `--home`으로 이동.
  2. `--disable` (`0xF3 0x00`)로 모터 토크를 풀고 손으로 로봇팔을 하늘(`0°`)이나 다른 자세로 옮긴 뒤 `--enable` (`0xF3 0x01`) 실행.
  3. 다시 `--home`을 실행하면 목표 위치로 가지 않고, 거꾸로 조금(찔끔) 움직였다가 원래 손으로 놓았던 자리로 돌아와 멈춤.
- **원인**:
  - MKS 드라이버 내부에는 **① 실제 자기 엔코더 카운터(`0x31`)**와 **② 절대 위치 명령(`0xF5`)이 참조하는 내부 펄스 좌표 카운터**가 별도로 존재함.
  - `--disable` 상태에서 손으로 축을 돌리면 `0x31` 엔코더 값은 갱신되지만, **모터 내부의 `0xF5` 기준 좌표는 `--disable` 직전의 위치(`home`)에 그대로 얼어붙어 있음**.
  - 실제로 CAN 레지스터를 조회했을 때 `0x31`은 `0` 근처였으나, 내부 위치 오차 레지스터 `PosErr(0x39)`가 `-43,815` / `+17,880` 틱씩 벌어져 있었음.
  - 이 상태에서 30Hz 궤적(`0° -> ... -> +69°`)을 보내면 모터가 자기 현재 위치를 `+69°`로 착각하고 `-` 방향으로 역행했다가 최종 목표(`0xF5 = +69°`, 실제 위치로는 `0°`)로 복귀해 버림.
- **해결 접근 및 실제 적용된 방법**:
  - **접근**: 모터 내부 `0xF5` 좌표계를 믿지 않고 항상 실제 자기 엔코더(`0x31`)를 진실의 원천으로 삼아, `--enable` 순간에 두 좌표계를 강제로 재동기화하기로 결정.
  - **적용 코드**:
    1. [mks_can_bridge_node.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/mks_can_bridge_node.py#L314-L352) `enable_all_motors(enable=True, sync_coordinates=True)`:
       - `--enable` 시 먼저 `read_encoder_carry()`(`0x31`)로 현재 물리적 각도를 읽어 `self.current_positions_rad[idx]`에 확보.
       - `0xF3 0x01`로 토크를 켠 뒤 즉시 **`0x92` (`CMD_SET_ZERO`)를 전송해 모터 내부의 꼬인 `0xF5` 좌표를 현재 위치 `0`으로 리셋**.
       - 동시에 방금 읽어둔 실제 절대 각도를 소프트웨어 오프셋(`self.joint_offsets_rad[idx]`)에 저장.
    2. [mks_can_bridge_node.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/mks_can_bridge_node.py#L292-L297) `send_abs_position()` 및 [poll_and_publish_loop()](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/mks_can_bridge_node.py#L451-L485):
       - 명령 전송 시 `hw_target_rad = target_rad - self.joint_offsets_rad[idx]`, 피드백 발행 시 `new_rad = hw_rad + self.joint_offsets_rad[idx]`로 변환하여 외부 ROS 2 절대 좌표계는 그대로 유지.
    3. [mks_can_bridge_node.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/mks_can_bridge_node.py#L507-L511) `joint_command_callback()`:
       - 사용자가 `--disable` 후 `--enable`을 깜빡하고 바로 이동 명령을 보내더라도 `if not self.motors_enabled:`를 감지해 자동으로 `enable_all_motors(True)` 및 동기화를 선행 실행.

---

### 1.2 전원 재인가 시 멀티턴 카운터(`0x31`) 초기화 및 오프셋 충돌
- **증상**:
  - 20:1 / 30:1 감속기 출력축에 절대 엔코더가 없고 MKS 내부 멀티턴 카운터(`carry`)는 휘발성 RAM에만 저장되므로, **모터 전원(12V/24V)을 껐다 켜면 당시 팔 자세가 무엇이든 무조건 `0.0°`로 초기화**됨.
  - 수직(`0°`)이 아닌 접힌 상태에서 전원을 켜고 IK 명령을 내리면 실제 각도와 IK 기준이 어긋나 팔이 몸체 쪽으로 이동하며 충돌 위험 발생.
- **해결 접근 및 실제 적용된 방법**:
  - **1차 시도 (디스크 자동 저장/복원)**:
    - [mks_can_bridge_node.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/mks_can_bridge_node.py#L368-L437)에 `_save_persisted_state()`와 `_restore_persisted_offsets()`를 구현하여 현재 각도를 `saps_arm_last_pose.json`에 0.5초마다 백업하고 재부팅 시 오프셋으로 복원하려 시도함.
  - **시도 결과 및 롤백**:
    - 전원 차단 중 손으로 팔을 움직였거나 모터 내부 영점과 파일 기록이 어긋난 상태로 재부팅하면 **잘못된 오프셋이 매번 덧씌워져 같은 방향으로 계속 누적 회전하는 부작용**이 확인됨.
    - 이에 [arm_params.yaml](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/config/arm_params.yaml#L12) 및 브리지 노드 기본값에서 `persist_joint_state: false`로 비활성화하고 기존 캐시 파일을 삭제함.
  - **최종 적용된 대안 (커스텀 포즈 저장 + 운용 원칙 분리)**:
    - [test_arm_move.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/test_arm_move.py#L249-L294) 및 [arm_task_planner.py](file:///home/a/saps_robot/saps_ws/src/saps_arm/scripts/arm_task_planner.py#L231-L246)에 원하는 대기/적재함 자세를 별도 저장(`--save-home`, `--save-drop`)하고 불러오는 `saps_arm_custom_poses.json` 기능 적용.
    - **명령 분리**: 영점 초기화(`--set-zero`)는 전원 인가 후 수직 자세에서 **최초 1회만** 실행하고, 이후 원점/홈 복귀 이동에는 `--zero`와 `--home`만 사용하도록 분리.

---

### 1.3 Stall / Clogging 보호 모드(`0x3E = 1`) 잠김 및 `0xF3` 무응답
- **증상**:
  - 특히 감속기가 없는 1:1 직결 `joint6`에서 제어 명령 시 모터가 전혀 움직이지 않으며, `--enable` (`0xF3 0x01`)을 보내도 토크가 인가되지 않음.
- **원인**:
  - [arm_params.yaml](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/config/arm_params.yaml)에 `joint6` 속도가 `200 RPM` (`1200°/s`), 가속도 `100`으로 과도하게 설정되어 있어 그리퍼 관성을 이기지 못하고 즉시 Stall/Clogging 보호 모드(`0x3E = 1`)가 발동하며 토크가 강제 차단(`0x3A = 0`)됨.
  - MKS 펌웨어 특성상 한 번 `0x3E = 1`에 걸리면 `0xF3 0x01`만으로는 토크가 복구되지 않으며, **반드시 `0x3D` (Release Stall Protection)를 먼저 전송**해야 잠금이 해제됨.
- **해결 접근 및 실제 적용된 방법**:
  - **접근**: 1:1 직결 관절의 물리적 가속/속도 상한을 낮춰 Stall 진입 자체를 막고, 만약 진입하더라도 Enable 시 자동으로 보호를 해제하도록 처리.
  - **적용 코드/설정**:
    1. [mks_can_bridge_node.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/mks_can_bridge_node.py#L337-L343) `enable_all_motors()`: `CMD_ENABLE`(`0xF3 0x01`) 전송 직전에 항상 `CMD_RELEASE_STALL`(**`0x3D`**)를 먼저 전송하도록 수정.
    2. [arm_params.yaml](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/config/arm_params.yaml#L9-L33): `joint6`의 `max_rpms`를 `200` $\rightarrow$ **`40`**, `joint_accs`를 `100` $\rightarrow$ **`15`**(`default_acc: 30`)로 하향 조정.

---

## 2. CAN 통신 및 SocketCAN 계층 문제

### 2.1 CANable과 MKS MCU 간 오실레이터 클럭 편차 (`sample-point`, `sjw`)
- **증상**:
  - 기본 `bitrate 500000`으로만 인터페이스를 올리면(`sample-point 0.870`, `sjw 1`) 일부 모터(ID 3, 5 등)가 간헐적 혹은 지속적으로 CAN 프레임에 응답하지 않음.
- **원인**:
  - CANable v2(`gs_usb`, 170MHz 클럭)와 MKS 모터 MCU 오실레이터 간의 클럭/위상 오차를 기본 `sjw 1` 설정이 흡수하지 못함.
- **적용된 해결 방법**:
  - 샘플링 포인트를 산업 표준 `0.875`로 맞추고 재동기화 점프 폭(`sjw`)을 `4`로 확장하여 인터페이스 활성화:
    ```bash
    sudo ip link set can1 up type can bitrate 500000 sample-point 0.875 sjw 4
    ```

---

### 2.2 송신 큐 부족 (`ENOBUFS` / Error Code 105) 및 `Transmit buffer full`
- **증상**:
  - `[CAN ID 0x01] TX error: Failed to transmit: No buffer space available [Error Code 105]` 또는 `Transmit buffer full` 경고 반복 발생.
- **원인**:
  - Linux SocketCAN 기본 `txqueuelen`이 `10`으로 매우 작아 30Hz 6축 연속 폴링 및 명령 송신 시 버퍼가 즉시 고갈됨.
  - 또한 모터 전원이 꺼져 있거나 배선 문제로 버스에서 하드웨어 ACK를 받지 못하면 CANable 내부 3개 하드웨어 TX 메일박스가 가득 차며 `Transmit buffer full` 발생.
- **적용된 해결 방법**:
  1. OS 송신 큐 크기를 `10` $\rightarrow$ `1000`으로 확장 (`sudo ip link set can1 txqueuelen 1000`).
  2. [mks_can_bridge_node.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/mks_can_bridge_node.py#L191-L215) `_send_frame()`: `No buffer space` / `Error Code 105` 발생 시 즉시 실패 처리하지 않고 `2ms` 대기 후 최대 4회 재시도하는 로직 적용.
  3. 진단 절차 확립: `ip -details -statistics link show can1`로 `RX packets`가 `0`인지 확인해 모터 전원/ACK 여부 점검.

---

### 2.3 인터페이스 혼동 및 USB 재연결 시 소켓 끊김 (`Network is down [Error Code 100]`)
- **증상**:
  - `Failed to transmit: Network is down [Error Code 100]` 에러 발생.
- **원인**:
  - Jetson 내장 `mttcan`이 `can0`, USB CANable(`gs_usb`)이 `can1`으로 잡히는데 설정 파일 누락/손상 시 기본값 `can0`에 연결을 시도함.
  - 브리지 노드 실행 중 `ip link set can1 down/up`을 수행하거나 USB가 순간 재인식되면 커널 인터페이스 인덱스가 바뀌며 기존 소켓이 무효화됨.
- **적용된 해결 방법**:
  - [arm_params.yaml](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/config/arm_params.yaml#L3) 및 [mks_can_bridge_node.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/mks_can_bridge_node.py#L46)의 코드 내 기본 `can_interface`를 `can0` $\rightarrow$ **`can1`**으로 변경하여 설정 파일 없이 실행해도 `can1`을 물도록 고정.

---

## 3. ROS 2 궤적 생성 및 기구학 연동 문제

### 3.1 시간 비동기화 단발성 명령으로 인한 경로 이탈 및 급발진
- **증상**:
  - `test_arm_move --zero` / `--home` 실행 시 각 관절이 이동 각도 차이를 맞추지 않고 각자 최고 속도(`300 RPM`)로 회전하여, 이동 각도가 작은 어깨(`J2` 26°)가 먼저 도달하고 팔꿈치(`J3` 89°)가 뒤늦게 펴지며 팔이 앞쪽으로 위험하게 뻗음.
- **적용된 해결 방법**:
  - [test_arm_move.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/test_arm_move.py#L105-L173) `publish_command()`에 `ik_controller_dh.py`와 동일한 **30Hz 시간 동기화 5차 다항식(Quintic Minimum-Jerk) 궤적 보간** 내장:
    - 가장 많이 회전하는 관절(`max_delta_rad`)과 최대 허용 각속도(`--max-vel`, 기본 `25.0°/s`)를 기준으로 전체 이동 시간 `duration`을 계산.
    - 모든 관절이 매 스텝(`30Hz`) 동일한 정규화 스케일 $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$ 및 동적 속도($1.2\times$ 여유분)를 따라 움직여 **모든 관절이 동시에 출발하고 동시에 도착**하도록 개선.

---

### 3.2 ROS 2 DDS Discovery 지연에 의한 명령 누락
- **증상**:
  - 일회성 CLI 스크립트(`test_arm_move.py`) 실행 시 0.2초 대기 후 1회만 퍼블리시하고 종료하면 DDS 매칭 지연으로 명령이 간헐적으로 무시됨.
- **적용된 해결 방법**:
  - [test_arm_move.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/test_arm_move.py#L65-L83) `wait_for_subscribers()`로 `/arm/joint_commands` 구독자 연결(`get_subscription_count() > 0`)을 먼저 확인한 뒤 발행하며, 단발성 직접 명령 시 3회 연속 발행하도록 수정.

---

### 3.3 관절 회전 방향 부호(`directions`) 불일치
- **증상**:
  - 기본값 `[1, 1, 1, 1, 1, 1]` 상태에서 IK 목표 전송 시 실제 로봇팔이 앞쪽이 아닌 몸체 뒤쪽으로 꺾임.
- **적용된 해결 방법**:
  - [arm_params.yaml](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/config/arm_params.yaml#L30) 및 [mks_can_bridge_node.py](file:///home/a/saps_robot/saps_ws/src/saps_arm_can/saps_arm_can/mks_can_bridge_node.py#L68)의 `directions`를 **`[1, -1, 1, -1, 1, 1]`**로 보정 (`J2`, `J4` 반전).

---

### 3.4 고부하 자세(`drop` $\rightarrow$ `home`) 복귀 시 스텝모터 토크 한계
- **현상**:
  - 팔을 길게 뻗은 상태에서 `drop` $\rightarrow$ `home`으로 들어 올릴 때 중력 모멘트로 인해 감속기/모터가 무게를 버티지 못하고 상승 실패 가능.
- **권장 완화 방안 (SW/파라미터)**:
  - 스텝모터는 저속일수록 토크가 크므로 복귀 시 `--max-vel 10.0` 이하로 속도 제한.
  - 필요 시 CAN 명령(`0x83`)으로 구동 전류 상향 또는 팔꿈치(`J3`, `J4`)를 먼저 접어 모멘트 암을 줄인 뒤 어깨(`J2`)를 올리는 2단계 복귀 적용 가능.

---

## 4. 표준 실행 및 안전 운용 체크리스트

```bash
# 1. CAN 인터페이스 활성화 (500kbps, 클럭 보정, 큐 확장)
sudo ip link set can1 down
sudo ip link set can1 txqueuelen 1000
sudo ip link set can1 up type can bitrate 500000 sample-point 0.875 sjw 4

# 2. CAN 브리지 노드 실행
cd ~/saps_robot/saps_ws && source install/setup.bash
ros2 launch saps_arm_can arm_can.launch.py

# 3. 전원 인가 후 수직(하늘) 자세에서 최초 1회만 영점 설정
ros2 run saps_arm_can test_arm_move --set-zero

# 4. 이후 이동 테스트 (set-zero 재호출 금지)
ros2 run saps_arm_can test_arm_move --home --max-vel 20.0
ros2 run saps_arm_can test_arm_move --zero --max-vel 20.0
```
