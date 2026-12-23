# SAPS 모바일 매니퓰레이션(Nav2 자율주행 + 강화학습 로봇팔 파지) 통합 계획서
**문서 버전**: v2.0 (모듈형 파이프라인 & 관절 직접 제어 강화학습 확정판)  
**최종 업데이트**: 2026-12-02  

**시스템 및 하드웨어 사양**:
- **학습 워크스테이션 (Training PC)**: Intel Core Ultra 7 265K + **NVIDIA GeForce RTX 5080** (Blackwell, CUDA 12.8+ / Isaac Lab)
- **온보드 두뇌 (Inference Target)**: **NVIDIA Jetson Orin Nano (8GB / 20W 모드)**, Ubuntu 22.04, ROS 2 Humble (`ROS_DOMAIN_ID=7`)
- **로버 베이스**: 4륜 메카넘 베이스 (RP2350 Pico 2 W micro-ROS + ICM20948 IMU, `saps_navigation` Nav2 연동)
- **매니퓰레이터**: 6축 MKS SERVO42D/57D CAN 스텝서보 (`500kbps` SocketCAN, `30Hz` 제어) + Dynamixel 4절 링크 평행 그리퍼
- **센서 & 비전**: Intel RealSense D455 RGB-D (`stone_detector_node` YOLO 3D 검출) + 손바닥 Eye-in-Hand `VL53L8CX` 8×8 ToF (`vl53l8cx_ft232h`)

---

## 1. 아키텍처 설계 배경 및 핵심 전략

### 왜 "Nav2 주행 + 강화학습(`PPO + MLP`) 로봇팔 파지" 분리 구조인가?
1. **기존 규칙 기반(IK + 고정 상태머신) 파지의 한계 극복**:
   - 기존 해석적 IK 방식은 D455 카메라의 Depth·캘리브레이션 오차(±2~3cm)가 발생하거나 비정형 물체(울퉁불퉁한 돌멩이 등)가 놓여 있을 때 허공을 집거나 그리퍼 끝이 걸리는 한계가 있음.
   - 물체를 집으려다 살짝 굴러가거나 밀리면 고정된 순차 상태머신은 재시도 없이 빈손으로 복귀함.
2. **초기 전신(Whole-Body) 통짜 학습 대비 압도적인 안정성과 효율**:
   - 원거리 이동과 장애물 회피는 전통적 자율주행 스택인 **Nav2**가 가장 안정적이며, 로버가 완전 정지한 상태에서 팔만 움직이므로 메카넘 휠 바닥 슬립(Slip) 변수가 제거되어 **Sim-to-Real 성공률이 극대화**됨.
   - 원본 카메라 이미지를 통째로 넣는 무거운 모델 대신, 이미 구현된 **D455 3D 좌표 + 손바닥 8×8 ToF 거리 격자** 숫자 벡터만 입력으로 사용하므로 **초경량 신경망(`MLP [256, 128, 64]`, 1MB 미만)**으로 Jetson Orin Nano 메모리 부담 없이 실시간 구동 가능.

---

## 2. 전체 실행 시퀀스 및 시스템 아키텍처

```text
[1단계: 원거리 탐색 및 접근 (Nav2 전담)]
  D455 YOLO 타겟 3D 검출 (/rover/stone_3d_point)
       │
       ▼
  물체 전방 30~40cm 최적 작업 지점(Goal Pose) 산출 ──▶ Nav2 (/navigate_to_pose) 주행 후 완전 정지 (/cmd_vel = 0)
                                                               │
[2단계: 실시간 폐루프 자율 파지 (강화학습 PPO 정책 전담 - 30Hz)]  ▼
  ┌────────────────────────────────────────────────────────────────────────────┐
  │ 관측 입력 (Observation: 88차원 Float 벡터)                                 │
  │  - 6축 현재 관절 각도 (6) & 각속도 (6) + 그리퍼 현재 각도 (1)              │
  │  - 그리퍼 파지 부하 감지 신호 (1, AX-18 Present Load 대응 0/1 상태값)      │
  │  - D455 기준 물체 상대 좌표 (3, 대략적 위치 힌트)                          │
  │  - 손바닥 VL53L8CX 8×8 ToF 실시간 거리 격자 (64, 근접 입체 형상 피드백)    │
  │  - 직전 스텝 행동값 (7, 스텝서보 떨림 억제용)                              │
  └────────────────────────────────────┬───────────────────────────────────────┘
                                       ▼
  ┌────────────────────────────────────────────────────────────────────────────┐
  │ 강화학습 정책 추론: PPO + MLP [256, 128, 64] (ONNX / Jetson < 1ms 추론)    │
  │  - 6축 관절 직접 제어 (Joint-Space Relative Action: Δq1~Δq6) + 그리퍼 개폐 │
  │  - 역할: 타겟 접근 ──▶ ToF 기반 입체 각도 정렬 ──▶ 파지(Grasp) ──▶ 상승(Lift)│
  └────────────────────────────────────┬───────────────────────────────────────┘
                                       │ (Lift 성공 판정 후 바통 터치)
[3단계: 수거 완료 및 복귀 (기존 안전 궤적 + Nav2 재가동)]       ▼
  5차 다항식 최소 저크 궤적으로 적재함 투하(drop_pose) 및 홈 복귀(home_pose) ──▶ Nav2 다음 목적지 출발
```

---

## 3. 강화학습 모델 및 입출력 상세 명세 (`Isaac Lab` + `RSL-RL`)

### ① 모델 선정 요약

| 항목 | 확정 사양 | 선정 이유 |
| :--- | :--- | :--- |
| **학습 프레임워크** | **NVIDIA Isaac Lab + RSL-RL (`PPO`)** | RTX 5080에서 4,096개 병렬 로봇팔 동시 시뮬레이션 (5~15분 내 고속 수렴) |
| **신경망 구조** | **3층 완전연결 MLP (`[256, 128, 64]`, `ELU`)** | 파라미터 약 6만 개(< 1MB), Jetson Orin Nano에서 `Nav2 + YOLO`와 동시 실행 시 메모리 점유 극소 |
| **제어 방식** | **6축 관절 직접 제어 (Joint-Space RL)** | 역기구학(IK) 특이점 없이 접근·손목 비틀기·그리퍼 타이밍을 단일 정책으로 자연스럽게 연결 |
| **제어 주기** | 물리 `120Hz` / 정책 추론 **`30Hz`** (`decimation=4`) | [arm_params.yaml](file:///home/th/saps_robot/saps_ws/src/saps_arm_can/config/arm_params.yaml)의 `poll_rate_hz: 30.0`과 1:1 동기화 |

### ② 관측 공간 (Observation Space: 총 `88차원`)
1. **관절 위치 (`6차원`)**: `joint1 ~ joint6` 현재 엔코더 각도 `[rad]` (`/arm/joint_states`)
2. **관절 속도 (`6차원`)**: `joint1 ~ joint6` 현재 각속도 `[rad/s]`
3. **그리퍼 상태 (`1차원`)**: `gripper_left_joint` 현재 각도 (`-0.25 rad` 닫힘 ~ `+0.60 rad` 열림)
4. **그리퍼 파지 부하 감지 (`1차원`)**: 물체 파지 시 모터 부하/접촉력 상승 여부 (`0.0 = 빈손` ↔ `1.0 = 물체 파지됨`, 실차 AX-18 `Present Load` 임계치 판별값과 1:1 대응)
5. **타겟 상대 좌표 (`3차원`)**: `base_link` 기준 D455가 검출한 물체 `(X, Y, Z) [m]` (`/rover/stone_3d_point`)
6. **손바닥 8×8 ToF 거리값 (`64차원`)**: `tof_joint` 기준 `VL53L8CX` 64구역 거리 `[m]` (`0.02 ~ 0.40m` 범위 클리핑 및 정규화)
7. **직전 행동 (`7차원`)**: 바로 이전 주기에 출력한 `Action` 벡터 (`a_{t-1}`)

### ③ 행동 공간 (Action Space: 총 `7차원`)
1. **6축 관절 증분 (`6차원`)**: `q_target = q_current + scale * Δq` 방식으로 `/arm/joint_commands` 발행
   - **관절별 실측 최대 속도 제한 반영** ([arm_params.yaml](file:///home/th/saps_robot/saps_ws/src/saps_arm_can/config/arm_params.yaml) 기어비 및 `max_rpms` 기준):
     - `J1` (20:1, 80 RPM): 최대 **`0.42 rad/s`**
     - `J2, J3` (30:1, 300 RPM): 최대 **`1.05 rad/s`**
     - `J4, J5` (20:1, 300 RPM): 최대 **`1.57 rad/s`**
     - `J6` (1:1, 40 RPM): 최대 **`3.14 rad/s`** (URDF 제한치 기준)
2. **그리퍼 개폐 명령 (`1차원`)**: `/joint_trajectory_controller/joint_trajectory`로 열기(`+0.60 rad`) / 닫기(`-0.25 rad`) 명령 전송

---

## 4. Sim-to-Real 극복 및 보상 함수 설계 전략

### ① URDF → USD 디지털 트윈 변환 ([saps_robot.xacro](file:///home/th/saps_robot/saps_ws/src/saps_bringup/urdf/saps_robot.xacro))
- `xacro`를 통해 생성한 `saps_robot.urdf`를 Isaac Lab URDF Importer로 변환하여 `saps_robot.usd` 구축.
- **베이스 고정(`fix_base = True`)**: 파지 단계에서 로버는 정지 상태이므로 베이스를 고정하여 물리 연산 효율 극대화.
- **4절 링크 그리퍼 및 3mm 실리콘 패드 처리**: `gripper_left_joint` 구동 시 맞물려 움직이는 종속 관절(`<mimic>`) 연동, 좌·우 집게 안쪽 면에 실측 두께 **`3mm` 고마찰 실리콘 패드(`정지마찰 1.35 / 동마찰 1.15 / 반발 0.0`)** 충돌체 추가.

### ② 도메인 랜덤화 (Domain Randomization) 필수 항목
1. **Nav2 정지 오차 흡수용 물체 스폰 랜덤화**:
   - 실제 주행 후 정지 오차(±5~10cm)에도 강건하도록, 작업 반경 내 타겟 초기 위치를 전후좌우 `±10cm`, 회전각 `0~360°` 범위에서 무작위 생성.
2. **D455 좌표 오차 주입**:
   - 정책에 입력되는 타겟 `(X, Y, Z)` 좌표에 `±1.5 ~ 2.5cm` 랜덤 오차를 섞어, 에이전트가 카메라 좌표만 맹신하지 않고 반드시 **손바닥 8×8 ToF 센서**로 최종 위치를 보정하도록 유도.
3. **VL53L8CX 8×8 ToF 센서 노이즈 모사**:
   - Isaac Lab `RayCaster` 측정값에 `±5~10mm` 가우시안 노이즈 + 무작위 픽셀 드롭아웃(결측 구역 모사) + 최대 거리 클리핑(`0.40m`) 적용.
4. **MKS CAN 스텝서보 진동(Chattering) 방지**:
   - 모터 응답 지연(1~2 스텝 딜레이) 모사 및 추론 노드 출력단에 EMA(지수이동평균) 스무딩 필터 적용.

### ③ 보상 함수 (Reward Shaping) 핵심 구성
- **접근 보상 (`r_reach`)**: 그리퍼 끝단(`gripper_tcp_joint`)과 물체 사이의 거리가 가까워질수록 연속 보상 부여.
- **ToF 중심 정렬 보상 (`r_tof_align`)**: 손바닥 ToF 시야 중앙 구역에 물체가 들어오고 그리퍼가 물체 장축과 수직으로 정렬될 때 보상 부여.
- **파지 및 들어올리기 보상 (`r_grasp_lift`)**: 양쪽 손가락이 물체와 접촉한 상태에서 물체 높이가 바닥 대비 `+6cm` 이상 들어 올려지면 큰 성공 보상 부여.
- **안전 및 스무딩 페널티 (`p_smooth`, `p_awkward_posture`, `p_joint_limits`, `p_self_collision`, `p_floor`)**:
  - 급격한 관절 명령 변화 억제: `||a_t - a_{t-1}||^2` 및 관절 속도 페널티 (스텝서보 탈조·진동 방지).
  - **기괴한 자세 및 전선 과회전 억제**: Elbow-Up 아치 유지(`J3 >= +0.20 rad`), 손목 역꺾임 방지, 베이스(`J1`) 불필요한 회전 억제, 손목(`J6`) 전선 꼬임 방지(`±95°` 안전 범위 유지), 관절 하드 리미트 근접 감점.
  - **자체 충돌 및 차체·카메라 보호**: 팔·그리퍼가 상완/어깨 링크 또는 로버 본체·전방 D455 카메라 안전 박스에 접근 시 감점 및 충돌 즉시 에피소드 강제 종료.
  - **12종 비정형 자연석 다중 에셋 학습**: 납작한 강자갈·길쭉한 화강암·모난 현무암 등 크기(`21~58mm`)와 무게(`30~68g`)가 다른 12종 다면체 암석 USD(`MultiUsdFileCfg`)를 환경별로 무작위 회전·배치하여 형상 일반화 달성.

---

## 5. 단계별 실행 로드맵 (Actionable Phases)

### Phase 1: RTX 5080 학습 환경 구축 및 로봇 USD 변환 (1주차)
- [ ] 워크스테이션(RTX 5080, Blackwell `sm_120`)에 CUDA 12.8+ 호환 PyTorch 및 최신 **Isaac Sim / Isaac Lab + RSL-RL** 환경 설치.
- [ ] [saps_robot.xacro](file:///home/th/saps_robot/saps_ws/src/saps_bringup/urdf/saps_robot.xacro)를 URDF $\rightarrow$ `saps_robot.usd`로 변환 후 6축 관절 한계, 속도 제한, 4절 링크 그리퍼 동작, `tof_joint` 좌표축 시각 검증.

### Phase 2: Isaac Lab 파지 환경 구현 및 PPO 학습 (1~2주차)
- [ ] 커스텀 강화학습 환경(`SapsArmGraspEnv`) 작성: 88차원 관측(8×8 ToF 및 그리퍼 파지 부하 감지 포함), 7차원 관절 증분 행동, 비정형 돌/상자 스폰 구성.
- [ ] 보상 함수 튜닝 및 도메인 랜덤화 적용 후 RTX 5080에서 `PPO + MLP [256, 128, 64]` 정책 학습 및 시뮬레이션 파지 성공률(90%+) 달성.

### Phase 3: ONNX 추출 및 Jetson Orin Nano 추론 노드 개발 (3주차)
- [ ] 학습된 정책을 `.onnx` 포맷으로 추출하여 Jetson Orin Nano에 배포.
- [ ] 기존 [ARM_CONTROL_ARCHITECTURE.md](file:///home/th/saps_robot/ARM_CONTROL_ARCHITECTURE.md) 토픽 규격(`/rover/stone_3d_point`, `/vl53l8cx/points`, `/arm/joint_states` $\rightarrow$ `/arm/joint_commands`)에 맞춘 `rl_arm_grasp_node.py` 구현.
- [ ] 안전 장치(관절 각도·속도 하드 리미트, 바닥 높이 하한선 가드, EMA 스무딩 필터, 비상 정지) 적용 후 정지 상태 실차 파지 테스트.

### Phase 4: Nav2 자율주행 연동 및 전 과정 통합 실증 (4주차~)
- [ ] `Nav2 접근 주행` $\rightarrow$ `정지 후 PPO 자율 파지 & Lift` $\rightarrow$ `5차 다항식 적재함 투하 & 홈 복귀` $\rightarrow$ `Nav2 복귀 주행` 전체 미션 시퀀서 연동.
- [ ] *(추후 Stage 2 확장 선택)* 작업 반경을 살짝 벗어나는 물체에 대해 근거리(Last-mile 30cm 이내) 로버 미세 이동(`vx, vy`)을 추가한 전신 협응으로 고도화.
