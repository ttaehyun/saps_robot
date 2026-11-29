from machine import Pin, I2C
import time
import sys
import select
from pca9685 import PCA9685
from ps2x import PS2Controller, PSB_START

# 디버깅 설정 (True: 모드 전환 및 자율주행 수신 로그 출력 / False: 순수 E: 데이터만 출력)
DEBUG_MODE = True

# 피코 2 W 내장 LED (수동 모드: OFF / 자율주행 모드: ON)
led = Pin("LED", Pin.OUT, value=0)

# 1. I2C0 및 하드웨어 초기화
i2c = I2C(0, sda=Pin(4), scl=Pin(5), freq=400000)
pwm = PCA9685(i2c, address=0x60)
pwm.set_pwm_freq(60)

ps2 = PS2Controller(clk_pin=19, cmd_pin=17, att_pin=16, dat_pin=18)
time.sleep_ms(200)
ps2.config_gamepad()

# 엔코더 핀 (M1:뒤왼, M2:뒤오, M3:앞오, M4:앞왼)
enc_a_pins = [Pin(p, Pin.IN, Pin.PULL_UP) for p in (6, 8, 10, 12)]
enc_b_pins = [Pin(p, Pin.IN, Pin.PULL_UP) for p in (7, 9, 11, 13)]
motor_flip = [1, 1, 1, 1]

positions = [0, 0, 0, 0]
prev_positions = [0, 0, 0, 0]
current_vel = [0.0, 0.0, 0.0, 0.0]
target_vel = [0.0, 0.0, 0.0, 0.0]
output_pwm = [0.0, 0.0, 0.0, 0.0]
integral = [0.0, 0.0, 0.0, 0.0]

# PI + Feed-Forward 게인 상수
Kp, Ki, Kf = 8.0, 1.0, 10.0

# 2. 엔코더 하드웨어 인터럽트 핸들러
def isr_m1(pin):
    positions[0] += -1 if enc_a_pins[0].value() == enc_b_pins[0].value() else 1

def isr_m2(pin):
    positions[1] += 1 if enc_a_pins[1].value() == enc_b_pins[1].value() else -1

def isr_m3(pin):
    positions[2] += -1 if enc_a_pins[2].value() == enc_b_pins[2].value() else 1

def isr_m4(pin):
    positions[3] += 1 if enc_a_pins[3].value() == enc_b_pins[3].value() else -1

for idx, handler in enumerate((isr_m1, isr_m2, isr_m3, isr_m4)):
    enc_a_pins[idx].irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=handler)

# 3. 모터 출력 및 노이즈 필터 함수
def set_motor(ch_a, ch_b, speed):
    val = min(abs(int(speed)), 4095)
    if speed > 0:
        pwm.set_pwm(ch_a, 0, val)
        pwm.set_pwm(ch_b, 0, 0)
    elif speed < 0:
        pwm.set_pwm(ch_a, 0, 0)
        pwm.set_pwm(ch_b, 0, val)
    else:
        pwm.set_pwm(ch_a, 0, 0)
        pwm.set_pwm(ch_b, 0, 0)

def stop_all():
    for ch_a, ch_b in ((8, 9), (10, 11), (14, 15), (12, 13)):
        set_motor(ch_a, ch_b, 0)

def median_of_5(buf):
    return sorted(buf)[2]

buf_lx = [128] * 5
buf_ly = [128] * 5
buf_rx = [128] * 5

# 4. USB 시리얼 비폐쇄형(Non-blocking) 폴링 객체
poll_obj = select.poll()
poll_obj.register(sys.stdin, select.POLLIN)
serial_buf = ""

is_auto_mode = False
start_btn_cnt = 0
last_time = time.ticks_ms()
last_serial_time = time.ticks_ms()
last_debug_time = time.ticks_ms()

if DEBUG_MODE:
    print("# [BOOT] 시작 모드: MANUAL (수동 주행 / 내장 LED OFF)")

# 5. 메인 제어 루프
try:
    while True:
        ps2.read_gamepad()

        # START 버튼 약 0.3초 홀드 시 수동 <-> 자율 모드 전환
        if ps2.button_pressed(PSB_START):
            start_btn_cnt += 1
            if start_btn_cnt > 15:
                is_auto_mode = not is_auto_mode
                led.value(1 if is_auto_mode else 0) # 모드에 따라 내장 LED 점등/소등
                start_btn_cnt = -50
                stop_all()
                last_serial_time = time.ticks_ms()
                target_vel = [0.0] * 4
                integral = [0.0] * 4
                
                if DEBUG_MODE:
                    mode_name = "AUTO (자율주행 대기중 / LED ON)" if is_auto_mode else "MANUAL (수동주행 / LED OFF)"
                    print(f"\n# ==========================================")
                    print(f"# >>> [MODE CHANGED] 현재 모드: {mode_name}")
                    print(f"# ==========================================\n")
        else:
            if start_btn_cnt > 0:
                start_btn_cnt = 0
            elif start_btn_cnt < 0:
                start_btn_cnt += 1

        if not is_auto_mode:
            # [수동 모드] PS2 조종기 + 5샘플 중간값 필터
            buf_ly = [ps2.ly] + buf_ly[:4]
            buf_lx = [ps2.lx] + buf_lx[:4]
            buf_rx = [ps2.rx] + buf_rx[:4]

            ly = -(median_of_5(buf_ly) - 128)
            lx = median_of_5(buf_lx) - 128
            rx = median_of_5(buf_rx) - 128

            if abs(ly) > 15 or abs(lx) > 15 or abs(rx) > 15:
                target_vel[0] = ly - lx + rx  # M1 (뒤왼)
                target_vel[1] = ly + lx - rx  # M2 (뒤오)
                target_vel[2] = ly - lx - rx  # M3 (앞오)
                target_vel[3] = ly + lx + rx  # M4 (앞왼)
            else:
                target_vel = [0.0] * 4
        else:
            # [자율 모드] 젯슨 USB 시리얼 수신 ("A:m1,m2,m3,m4\n")
            while poll_obj.poll(0):
                ch = sys.stdin.read(1)
                if ch == '\n':
                    if serial_buf.startswith("A:"):
                        parts = serial_buf[2:].split(',')
                        if len(parts) == 4:
                            try:
                                target_vel = [float(x) for x in parts]
                                last_serial_time = time.ticks_ms()
                                if DEBUG_MODE:
                                    print(f"# [AUTO RX] 목표 속도 수신 -> {target_vel}")
                            except ValueError:
                                pass
                    serial_buf = ""
                else:
                    serial_buf += ch

            # 500ms 통신 두절 시 자동 정지 (Failsafe)
            if time.ticks_diff(time.ticks_ms(), last_serial_time) > 500:
                target_vel = [0.0] * 4

        # 50ms 주기 PI 속도 연산 및 젯슨 엔코더 피드백 송신
        now = time.ticks_ms()
        if time.ticks_diff(now, last_time) >= 50:
            for i in range(4):
                pos = positions[i]
                current_vel[i] = pos - prev_positions[i]
                prev_positions[i] = pos

                error = target_vel[i] - current_vel[i]
                if target_vel[i] == 0:
                    integral[i] *= 0.5
                    if abs(current_vel[i]) <= 2:
                        integral[i] = 0.0
                else:
                    integral[i] = max(-400.0, min(400.0, integral[i] + error))

                pwm_val = (target_vel[i] * Kf) + (error * Kp) + (integral[i] * Ki)
                if target_vel[i] == 0 and abs(current_vel[i]) <= 2:
                    output_pwm[i] = 0.0
                else:
                    output_pwm[i] = max(-4095.0, min(4095.0, pwm_val))

            # 젯슨으로 엔코더 누적 위치 송신
            print(f"E:{positions[0]},{positions[1]},{positions[2]},{positions[3]}")
            
            # 자율주행 모드일 때 1초마다 현재 상태 리마인드 출력
            if DEBUG_MODE and is_auto_mode and time.ticks_diff(now, last_debug_time) >= 1000:
                print(f"# [STATUS: AUTO] 목표:{target_vel} | 현재속도:{[int(v) for v in current_vel]}")
                last_debug_time = now
                
            last_time = now

        # PCA9685 PWM 상시 출력
        set_motor(8, 9,   output_pwm[0] * motor_flip[0])
        set_motor(10, 11, output_pwm[1] * motor_flip[1])
        set_motor(14, 15, output_pwm[2] * motor_flip[2])
        set_motor(12, 13, output_pwm[3] * motor_flip[3])

        time.sleep_ms(5)

except KeyboardInterrupt:
    led.value(0)
    stop_all()