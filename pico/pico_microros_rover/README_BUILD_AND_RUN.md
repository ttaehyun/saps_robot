# Pico 2 W (RP2350) micro-ROS C/C++ 펌웨어 빌드 및 Jetson 실행 가이드

## 1. 권장 개발 환경 및 폴더 구조
- **빌드 프레임워크**: `Pico C/C++ SDK (v2.0.0+, PICO_BOARD=pico2_w)` + `micro_ros_raspberrypi_pico_sdk (humble)`
- **폴더 구조**:
  ```text
  pico/
  ├── micropython_backup/               # 기존 검증된 MicroPython 코드 백업본
  └── pico_microros_rover/              # 신규 C/C++ micro-ROS 펌웨어 프로젝트
      ├── CMakeLists.txt                # 1단계 핑 예제 및 2단계 통합 펌웨어 동시 빌드
      ├── include/
      │   ├── rover_config.hpp          # 확정 핀맵, 기구학 상수, PI 제어 게인
      │   ├── pca9685_driver.hpp        # PCA9685 60Hz 드라이버 (비차단 전원 대기 & Hot-Plug 자동 복구)
      │   ├── ps2x_bitbang.hpp          # PS2 무선 조종기 C++ 비트뱅잉 SPI & 5샘플 Median 필터
      │   └── quadrature_encoder.hpp    # 4채널 엔코더 카운터 (720 ticks/rev)
      └── src/
          ├── pico_uart_transports.cpp  # USB CDC Serial micro-ROS 트랜스포트
          ├── stage1_ping_main.cpp      # [1단계 검증] LED & /pico/ping_count 최소 예제
          └── main_rover.cpp            # [2단계 통합] 듀얼 코어 micro-ROS 로버 펌웨어
  ```

---

## 2. 펌웨어 빌드 방법 (UF2 파일 생성)

```bash
# 1. Pico SDK v2.0+ 및 micro_ros_raspberrypi_pico_sdk 준비 (최초 1회)
sudo apt update && sudo apt install -y cmake gcc-arm-none-eabi libnewlib-arm-none-eabi build-essential
git clone -b master https://github.com/raspberrypi/pico-sdk.git ~/pico-sdk
cd ~/pico-sdk && git submodule update --init
git clone -b humble https://github.com/micro-ROS/micro_ros_raspberrypi_pico_sdk.git ~/saps_robot/pico/micro_ros_raspberrypi_pico_sdk

# 2. 펌웨어 빌드
export PICO_SDK_PATH=~/pico-sdk
export MICRO_ROS_PICO_SDK_PATH=~/saps_robot/pico/micro_ros_raspberrypi_pico_sdk
cd ~/saps_robot/pico/pico_microros_rover
mkdir -p build && cd build
cmake .. -DPICO_BOARD=pico2_w
make -j4
```
빌드가 완료되면 `build/` 폴더 내에 2개의 UF2 파일이 생성됩니다:
1. **`pico_stage1_ping.uf2`**: [1단계 검증용] 에이전트 핑 연결 및 LED/토픽 테스트
2. **`pico_microros_rover.uf2`**: [2단계 통합본] PCA9685(전원 대기/자동 복구) + 4채널 엔코더 + PS2 듀얼코어 + micro-ROS

---

## 3. 단계별 젯슨(Jetson Orin Nano) 연동 및 실행 명령어

### [1단계 검증] `micro_ros_agent` 실행 및 핑 테스트
`pico_stage1_ping.uf2`를 Pico 2 W에 플래싱한 뒤 Jetson에서 아래 명령어를 실행합니다:
```bash
# micro-ROS Agent 실행 (Docker 방식 또는 네이티브 설치)
docker run -it --rm -v /dev:/dev --privileged --net=host microros/micro-ros-agent:humble serial --dev /dev/ttyACM0 -b 115200

# 새 터미널에서 토픽 확인
ros2 topic echo /pico/ping_count
```

### [2단계 & 3단계 통합] 로버 본체 펌웨어 + Jetson 오도메트리 노드 실행
`pico_microros_rover.uf2`를 플래싱한 뒤 Jetson에서 실행합니다:
```bash
# 터미널 1: micro_ros_agent 실행
docker run -it --rm -v /dev:/dev --privileged --net=host microros/micro-ros-agent:humble serial --dev /dev/ttyACM0 -b 115200

# 터미널 2: /wheel_ticks -> /odom_raw 변환 노드 실행
ros2 run saps_base pico_microros_odom_node.py

# 터미널 3: 엔코더 틱 및 자율모드 상태 확인 (PS2 START 버튼 0.3초 홀드로 모드 전환)
ros2 topic echo /wheel_ticks
ros2 topic echo /rover/is_auto
```
