# SAPS 6축 로봇팔 & 그리퍼 제어 아키텍처 및 알고리즘 명세서

**문서 버전**: v2.1 (6-DOF MKS CAN + Real-Time $C^2$ Quintic Replanning + VL53L8CX 2D PCA Wrist Roll)  
**최종 업데이트**: 2026-11-24  
**관련 패키지**:
- `saps_arm_can`: MKS SERVO42D/57D SocketCAN 하드웨어 브리지 및 시뮬레이션 드라이버
- `saps_arm`: 6축 정기구학(`fk_calc.py`), 해석적 역기구학 및 5차 다항식 궤적 제어기(`ik_controller_dh.py`), 자율 수거 시퀀서(`arm_task_planner.py`)
- `saps_bringup`: 6축 로봇팔 + 4절 링크 그리퍼 + 로버 통합 URDF(`saps_robot.xacro`) 및 RViz2 시각화(`display.launch.py`)

---

## 1. 전체 노드 및 토픽 데이터 흐름도 (Node & Topic Pipeline)

```mermaid
flowchart TD
    subgraph Perception ["1. 비전 및 거리 센서 계층"]
        D455["stone_detector_node<br/>(RealSense D455)"] -- "/rover/stone_3d_point<br/>(geometry_msgs/PointStamped)" --> TP
        TOF["vl53l8cx_node<br/>(Eye-in-Hand 8x8 ToF)"] -- "/vl53l8cx/points<br/>(sensor_msgs/PointCloud2)" --> TP
    end

    subgraph Planning ["2. 태스크 플래닝 & 역기구학/궤적 계층 (saps_arm)"]
        USER["사용자 / 상위 미션 서버"] -- "/collect_stone (Action)<br/>saps_interfaces/RoverCommand" --> TP["arm_task_planner.py<br/>(6단계 Pick & Place 상태머신)"]
        TP -- "1) 목표 3D 좌표 전송 (실시간 추종)<br/>/arm/ik_target (PointStamped)" --> IK["ik_controller_dh.py<br/>(6축 해석적 IK + C2 실시간 리플래닝)"]
        TP -- "2) ToF 2D PCA 손목 회전각<br/>/arm/wrist_roll_target (Float64)" --> IK
        IK -- "3) 이동 완료 신호<br/>/calc_done (std_msgs/Bool)" --> TP
    end

    subgraph Execution ["3. 하위 하드웨어 브리지 계층 (saps_arm_can & Dynamixel)"]
        IK -- "30Hz 스무스 각도/속도 스트리밍<br/>/arm/joint_commands (JointState)" --> CAN["mks_can_bridge_node.py<br/>(CAN 브리지 / 가상 시뮬레이터)"]
        TP -- "적재함/홈 포즈 30Hz 스트리밍<br/>/arm/joint_commands (JointState)" --> CAN
        TP -- "그리퍼 개폐 명령<br/>/joint_trajectory_controller/joint_trajectory" --> DXL["Dynamixel Controller<br/>(또는 가상 브리지)"]
        CAN -- "30Hz 실시간 엔코더 피드백<br/>/arm/joint_states (JointState)" --> IK
        CAN -- "/arm/joint_states" --> TP
        CAN -- "/arm/joint_states" --> FK["fk_calc.py<br/>(TCP 좌표 모니터)"]
        CAN -- "/arm/joint_states" --> JSP["joint_state_publisher<br/>(/joint_states 병합)"]
        JSP --> RSP["robot_state_publisher<br/>(/tf, /robot_description)"]
        RSP --> RVIZ["RViz2 3D 시각화"]
    end
```

---

## 2. 토픽 및 액션 상세 규격표

| 구분 | 이름 (Topic / Action) | 메시지 타입 | 발행 노드 (Publisher) | 구독 노드 (Subscriber) | 전달되는 값의 의미 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Action** | `/collect_stone` | `saps_interfaces/action/RoverCommand` | 사용자 / 미션 서버 | `arm_task_planner` | `"collect"` 명령 전송 시 6단계 자율 수거 시작 및 진행률(`progress %`) 피드백 반환 |
| **Topic** | `/rover/stone_3d_point` | `geometry_msgs/msg/PointStamped` | `stone_detector_node` (또는 테스트 퍼블리셔) | `arm_task_planner` | 카메라가 검출한 타겟(돌멩이)의 3차원 `(X, Y, Z) [m]` 위치 좌표 |
| **Topic** | `/arm/ik_target` | `geometry_msgs/msg/PointStamped` | `arm_task_planner` (또는 수동 명령) | `ik_controller_dh`, `RViz2` | 그리퍼 끝단(TCP)이 이동해야 할 `base_link` 기준 목표 `(X, Y, Z) [m]` 좌표 (이동 중 새 좌표 수신 시 $C^2$ 연속 실시간 리플래닝 수행) |
| **Topic** | `/arm/wrist_roll_target` | `std_msgs/msg/Float64` | `arm_task_planner` (ToF 2D PCA) | `ik_controller_dh` | VL53L8CX 2D PCA로 계산된 목표 손목 회전각(`joint6 [rad]`). 하강 중 수신 시 멈춤 없이 동시에 손목 회전 리플래닝 반영 |
| **Topic** | `/calc_done` | `std_msgs/Bool` | `ik_controller_dh` | `arm_task_planner` | IK 해 계산 및 5차 다항식 궤적 이동이 **최종 완료**되었을 때 `True` 발행 (실패 시 `False`) |
| **Topic** | `/arm/joint_commands` | `sensor_msgs/msg/JointState` | `ik_controller_dh`, `arm_task_planner`, `test_arm_move` | `mks_can_bridge_node` | 6축 관절(`joint1~joint6`)의 목표 절대 각도(`position [rad]`) 및 목표 각속도(`velocity [rad/s]`) |
| **Topic** | `/arm/joint_states` | `sensor_msgs/msg/JointState` | `mks_can_bridge_node` | `ik_controller_dh`, `arm_task_planner`, `fk_calc`, `joint_state_publisher` | 30Hz 주기로 읽어들인 6축 모터의 현재 실제 누적 엔코더 각도(`rad`) 및 각속도(`rad/s`) |
| **Topic** | `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | `arm_task_planner` | `dynamixel_hardware` (또는 시뮬레이션 브리지) | 4절 링크 그리퍼 메인 관절(`gripper_left_joint`)의 열기(`+0.60 rad`) / 닫기(`-0.25 rad`) 명령 |
| **Topic** | `/vl53l8cx/points` | `sensor_msgs/msg/PointCloud2` | `vl53l8cx_node` | `arm_task_planner` | 그리퍼 손바닥 내부 ToF 센서의 8×8 다중 구역 3D 포인트 클라우드 (`tof_link` 기준) |

---

## 3. 수거 작업(`arm_task_planner.py`)의 단계별 동작 순서

`/collect_stone` 액션이 호출되면 다음 6단계 상태머신이 순차적으로 진행됩니다:

1. **타겟 좌표 획득 및 TF 변환**:
   - `/rover/stone_3d_point`에서 돌멩이 좌표를 수신하고, `tf2`를 이용해 로버 중심 좌표계(`base_link`) 기준 `(X, Y, Z)`로 변환합니다.
2. **[1/6] 상공 접근 (APPROACH + 실시간 타겟 리플래닝)**:
   - 그리퍼를 열고(`+0.60 rad`), 돌멩이 바로 위 6cm 지점 `(X, Y, Z + 0.06m)`를 `/arm/ik_target`으로 발행합니다.
   - 이동 도중 돌멩이가 `12mm`(`realtime_replan_threshold_m`) 이상 움직이면 즉시 새 목표 좌표를 발행하여 **멈춤 없이 궤적을 실시간 리플래닝**합니다.
3. **Eye-in-Hand VL53L8CX 2D PCA 손목 회전각 추출 및 XY/Z 미세 정렬**:
   - 상공에서 손바닥 ToF 센서(`/vl53l8cx/points`) 8×8 점군 중 바닥면보다 튀어나온 돌멩이 점군을 분리합니다.
   - `use_tof_wrist_rotation:=True` (기본 활성화): 2D 중심 모멘트(PCA)로 돌멩이의 장축 방향각 $\theta$를 추출하여 `/arm/wrist_roll_target`으로 발행합니다.
   - `use_tof_alignment:=True` (선택): 점군 3D 무게중심을 이용해 `(X, Y, Z)` 파지 좌표를 정밀 보정합니다.
4. **[2/6] 수직 하강 및 손목 동시 회전 (GRASP + 동시 J6 회전 & 실시간 리플래닝)**:
   - 돌멩이 중심 좌표 `(X, Y, Z)`로 하강하면서 **동시에 손목(`joint6`)이 목표 회전각으로 부드럽게 회전**합니다.
   - 하강하는 도중에도 ToF 2D PCA 각도가 `5°`(`realtime_roll_threshold_rad`) 이상 갱신되거나 돌멩이가 움직이면 실시간 $C^2$ 연속 리플래닝으로 착지 순간까지 정밀하게 추적합니다.
5. **[3/6] 그리퍼 닫기 (CLOSE GRIPPER)**:
   - `gripper_left_joint`에 `-0.25 rad` 명령을 보내 4절 링크 평행 그리퍼로 물체를 파지합니다.
6. **[4/6] 수직 상승 (LIFT)**:
   - 물체를 잡은 채로 `(X, Y, Z + 0.08m)` 상공으로 수직 상승합니다.
7. **[5/6] 적재함 이동 및 투하 (COLLECTION BIN & RELEASE)**:
   - 지정된 적재함 관절 각도(`drop_pose_csv`)까지 5차 다항식 궤적으로 부드럽게 이동한 후, 그리퍼를 열어(`+0.60 rad`) 돌멩이를 적재함에 넣습니다.
8. **[6/6] 홈 복귀 (RETURN HOME)**:
   - 초기 대기 자세(`home_pose_csv`)로 5차 다항식 궤적을 따라 복귀하고 액션 성공(`Succeeded`)을 반환합니다.

---

## 4. 적용된 핵심 알고리즘 상세 설명

### 알고리즘 ①: 6축 해석적 역기구학 (Analytical 4-Pitch Planar-Reduced IK)
`saps_robot.xacro`의 기구학적 대칭성을 활용하여 수치 반복법(Numerical Jacobian) 없이 **단 수십 마이크로초($\mu\text{s}$) 만에 정확한 해를 닫힌 형태(Closed-form)로 구합니다.**

1. **측면 편심(Y-Offset) 완전 상쇄 원리**:
   - J2(`+0.072m`), J3(`-0.072m`), J4(`+0.0485m`), J5(`-0.0485m`)의 Y축 오프셋 합이 정확히 **`0.0000 m`**입니다.
   - 따라서 베이스 회전각 $q_1$은 타겟 $(X, Y)$로부터 즉시 결정됩니다:
     $$q_1 = \operatorname{atan2}(Y - Y_0,\; X - X_0) \quad (X_0 = 0.095\text{ m},\; Y_0 = 0.0\text{ m})$$
2. **그리퍼 진입 피치각($\Phi$) 구속 및 손목 중심(J5) 분리**:
   - 수직 $+Z$축 기준 누적 피치각 $\Phi = q_2 + q_3 + q_4 + q_5 = \frac{\pi}{2} - \theta_{\text{pitch}}$를 이용해 손목 피치 중심(J5)의 반경-높이 좌표 $(r_5, z_5)$를 분리합니다:
     $$r_5 = \sqrt{(X - X_0)^2 + (Y - Y_0)^2} - L_5 \sin(\Phi)$$
     $$z_5 = (Z - Z_{\text{J2}}) - L_5 \cos(\Phi)$$
     *(여기서 $Z_{\text{J2}} = 0.230\text{ m}$, $L_5 = 0.188\text{ m}$)*
3. **여유자유도(Redundancy) 아치형 분배 및 2링크 코사인 법칙**:
   - 전완 링크($L_4 = 0.100\text{ m}$)의 누적 각도 $\alpha_4 = q_2 + q_3 + q_4$를 J2$\rightarrow$J5 방향각과 $\Phi$ 사이의 내분점들로 샘플링하여 J4 위치 $(r_4, z_4)$를 구합니다.
   - 상완($L_2 = 0.200\text{ m}$)과 전완1($L_3 = 0.200\text{ m}$)에 제2코사인 법칙을 적용해 $(q_2, q_3)$를 구합니다:
     $$\cos(q_3) = \frac{r_4^2 + z_4^2 - L_2^2 - L_3^2}{2 L_2 L_3}$$
   - 팔꿈치가 위로 솟는 **Elbow-Up($q_3 \ge 0$)** 해에 가중치를 부여하여 로봇팔이 바닥이나 로버 차체를 치지 않고 항상 안전한 아치 형태로 접근하도록 보장합니다.

---

### 알고리즘 ②: 5차 다항식 최소 저크 궤적 보간 (Quintic Minimum-Jerk Trajectory)
모터가 출발하거나 멈출 때 발생하는 관성 충격(Jerk, 가속도의 급변)을 **수학적으로 '0'**으로 만드는 표준 궤적 생성 알고리즘입니다.

- 정규화된 시간 $\tau = \frac{t}{T} \in [0, 1]$에 대해 위치 스케일 함수 $s(\tau)$를 5차 다항식으로 정의합니다:
  $$s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$$
- **속도 프로파일 (종 모양의 부드러운 곡선)**:
  $$\dot{s}(\tau) = \frac{30\tau^2 - 60\tau^3 + 30\tau^4}{T}$$
  - 출발($\tau=0$) 및 도착($\tau=1$) 시점에 $\dot{s}(0) = \dot{s}(1) = 0$
- **가속도 프로파일 (시작과 끝에서 가속도 충격 0)**:
  $$\ddot{s}(\tau) = \frac{60\tau - 180\tau^2 + 120\tau^3}{T^2}$$
  - 출발($\tau=0$) 및 도착($\tau=1$) 시점에 $\ddot{s}(0) = \ddot{s}(1) = 0$
- **시간 동기화 (Time-Synchronized Multi-Axis)**:
  - 6개 관절의 이동 각도 차이가 서로 달라도 동일한 $T$를 공유하므로, **6개 관절이 정확히 같은 시각에 부드럽게 출발하여 정확히 같은 시각에 동시에 멈춥니다.**

---

### 알고리즘 ③: 이동 거리 비례 자동 시간 스케일링 (Adaptive Velocity Scaling)
거리가 먼 목표점으로 갈 때 로봇팔이 너무 빠르게 확 움직이는 현상을 방지하기 위해 적용된 알고리즘입니다.

- 5차 다항식의 최대 순간 속도는 정중앙($\tau = 0.5$)에서 발생하며, 평균 속도의 **$1.875$배($\frac{15}{8}$)**입니다:
  $$\omega_{\text{peak}} = \frac{1.875 \cdot \max_i |\Delta q_i|}{T}$$
- 가장 많이 회전해야 하는 관절의 최대 각속도가 설정된 허용 각속도(`max_joint_vel_deg_s`, 기본값 `40.0 deg/s`)를 절대 넘지 않도록 실제 이동 시간 $T_{\text{effective}}$를 자동으로 늘려줍니다:
  $$T_{\text{effective}} = \max\left(\text{move\_time},\; \frac{1.875 \cdot \max_i |\Delta q_i|}{\omega_{\max}}\right)$$
  - **짧은 이동 (예: 상공에서 바닥으로 6cm 하강, $\Delta q \approx 15^\circ$)**: 기본 `move_time` (`2.0초`) 동안 부드럽게 이동.
  - **먼 거리 이동 (예: 수직 홈 자세에서 바닥 끝으로 $120^\circ$ 대이동)**: 자동으로 이동 시간을 **`5.63초`**로 늘려, 먼 거리로 갈 때도 항상 일정한 안전 속도(`40°/s` 이하)로 차분하게 이동합니다.

---

### 알고리즘 ④: 실시간 $C^2$ 연속 5차 다항식 궤적 리플래닝 (Real-Time Quintic Trajectory Replanning)
로봇팔이 이동하는 도중에 목표물(돌멩이)이 움직이거나 손목 회전각(J6)이 갱신되었을 때, **모터의 속도·가속도 불연속(충격이나 탈조) 없이 비행 중에 매끄럽게 궤적을 갈아끼우는 알고리즘**입니다.

1. **비영(Non-zero) 초기 경계조건 상속**:
   - 새 목표가 들어온 시점 $t_{\text{switch}}$에서 현재 진행 중이던 다항식의 **순간 위치 $q_0$, 순간 속도 $v_0$, 순간 가속도 $a_0$**를 해석적으로 샘플링합니다.
2. **일반화된 5차 다항식 계수 해법**:
   - 새로운 남은 시간 구간 $t \in [0, T]$에 대해 $q(t) = c_0 + c_1 t + c_2 t^2 + c_3 t^3 + c_4 t^4 + c_5 t^5$의 6개 계수를 닫힌 형태로 즉시 계산합니다 ($h = q_f - q_0$, 도착 속도 $v_f = 0$, 도착 가속도 $a_f = 0$):
     $$c_0 = q_0, \quad c_1 = v_0, \quad c_2 = \frac{1}{2} a_0$$
     $$c_3 = \frac{20h - 12 v_0 T - 3 a_0 T^2}{2 T^3}, \quad c_4 = \frac{-30h + 16 v_0 T + 3 a_0 T^2}{2 T^4}, \quad c_5 = \frac{12h - 6 v_0 T - a_0 T^2}{2 T^5}$$
   - 이로써 전환 순간($t=0$)에 위치·속도·가속도가 100% 연속($C^2$ Continuity)으로 이어져, 스텝모터가 덜컹거리지 않고 부드러운 곡선을 그리며 새 목표점으로 휘어져 들어갑니다.

---

### 알고리즘 ⑤: VL53L8CX 8×8 ToF 기반 2D PCA(주성분 분석) 손목 회전 정렬
그리퍼 손바닥에 장착된 Eye-in-Hand VL53L8CX(8×8 멀티존 dToF) 점군으로부터 물체의 기울어진 방향(Orientation)을 추출하여, 하강과 동시에 그리퍼 집게가 물체의 좁은 폭을 정확히 감싸도록 `joint6`를 회전시키는 알고리즘입니다.

1. **전경(돌멩이) 점군 분리**:
   - 64개 구역의 깊이값 중 바닥면 중앙값(Median Depth)보다 `12mm` 이상 가까운(튀어나온) 점군 $\{(x_i, y_i, z_i)\}_{i=1}^N$을 분리합니다.
2. **2D 공분산 행렬 및 2차 중심 모멘트 계산**:
   - 센서 평면(`tof_link` XY)에서의 무게중심 $(\bar{x}, \bar{y})$를 구한 뒤 2차 중심 모멘트를 계산합니다:
     $$\mu_{20} = \frac{1}{N}\sum (x_i - \bar{x})^2, \quad \mu_{02} = \frac{1}{N}\sum (y_i - \bar{y})^2, \quad \mu_{11} = \frac{1}{N}\sum (x_i - \bar{x})(y_i - \bar{y})$$
3. **주축 각도(Principal Axis Angle) 산출 및 대칭 폴딩**:
   $$\theta_{\text{local}} = \frac{1}{2} \operatorname{atan2}(2\mu_{11},\; \mu_{20} - \mu_{02}) \in \left[-\frac{\pi}{2}, +\frac{\pi}{2}\right]$$
   - 대칭형 4절 링크 평행 그리퍼는 $180^\circ$ 대칭이므로, 목표 관절각 $q_{6,\text{target}} = q_{6,\text{current}} + \theta_{\text{local}}$을 $\left[-\frac{\pi}{2}, +\frac{\pi}{2}\right]$ 범위로 폴딩하여 불필요한 과회전 없이 최단 각도로 정렬합니다.

---

## 5. 로봇팔 이동 속도 조절 방법 (파라미터 설정 가이드)

시뮬레이션이나 실제 로봇에서 로봇팔이 움직이는 전체 속도를 더 느리게 또는 더 빠르게 바꾸고 싶다면 아래 파라미터로 언제든 조절할 수 있습니다:

### ① `ik_controller_dh.py` 및 `arm_task_planner.py` 속도 파라미터
- **`max_joint_vel_deg_s`** (기본값: `40.0` [도/초]):
  - **먼 거리로 이동할 때의 최고 속도 제한**입니다.
  - 더 천천히 묵직하게 움직이게 하려면 `25.0` 또는 `30.0`으로 낮추고, 더 빠르게 하려면 `60.0`으로 높입니다.
- **`move_time`** (기본값: `2.0` [초]):
  - 짧은 거리를 이동할 때 보장되는 최소 이동 시간입니다.

**실행 시 터미널에서 바로 속도를 늦춰서 켜는 예시**:
```bash
# 최고 관절 각속도를 초당 25도로 제한하고 최소 이동 시간을 2.5초로 설정하여 실행
ros2 run saps_arm ik_controller_dh.py --ros-args -p max_joint_vel_deg_s:=25.0 -p move_time:=2.5
```

### ② 실제 CAN 모터 하드웨어 속도 상한 (`saps_arm_can/config/arm_params.yaml`)
- **`max_rpms: [200, 300, 300, 300, 300, 200]`**: 각 모터 축(감속기 입력축)의 물리적 최고 RPM 상한선입니다.
- **`joint_accs: [100, 100, 100, 100, 100, 100]`**: MKS 모터 드라이버 내부의 하드웨어 사다리꼴 가속도 값(0~255)입니다.
