import smbus2
import time

# --- 하드웨어 설정 ---
I2C_BUS = 1             # Pin 27(SDA), Pin 28(SCL) 연결 시 1번 버스
INA226_ADDR = 0x41      # A0 납땜 보드면 0x41, 기본 상태면 0x40
SHUNT_OHMS = 0.01        # 모듈 기본 R100 저항 = 0.1Ω (R002 보드면 0.002로 수정)
VOLTAGE_SCALE = 0.945068    # 멀티미터(12.0V) 기준 보정 계수 (필요시 1.0으로 비교)
# --- INA226 레지스터 주소 ---
REG_CONFIG = 0x00
REG_SHUNT_VOLT = 0x01
REG_BUS_VOLT = 0x02

bus = smbus2.SMBus(I2C_BUS)

def init_ina226():
    # 평균 16샘플링, 변환시간 1.1ms, 연속 측정 모드 (0x4527)
    config = 0x4527
    bus.write_i2c_block_data(INA226_ADDR, REG_CONFIG, [(config >> 8) & 0xFF, config & 0xFF])

def read_signed_16(reg):
    data = bus.read_i2c_block_data(INA226_ADDR, reg, 2)
    val = (data[0] << 8) | data[1]
    return val - 65536 if val > 32767 else val

def read_voltage_current():
    # 1. 버스 전압 읽기 (1 LSB = 1.25 mV)
    v_data = bus.read_i2c_block_data(INA226_ADDR, REG_BUS_VOLT, 2)
    raw_bus = (v_data[0] << 8) | v_data[1]
    voltage = raw_bus * 0.00125 * VOLTAGE_SCALE # 단위: V

    # 2. 션트 전압 읽기 (1 LSB = 2.5 uV) -> 옴의 법칙(I = V / R)으로 전류 계산
    raw_shunt = read_signed_16(REG_SHUNT_VOLT)
    shunt_voltage = raw_shunt * 0.0000025  # 단위: V
    current = shunt_voltage / SHUNT_OHMS   # 단위: A (+: 방전, -: 충전)

    power = voltage * abs(current)         # 단위: W
    return voltage, current, power

def calc_3s_soc(voltage):
    # 3S 리튬이온 배터리 전압 기반 잔량(%) 환산 (10.5V = 0% ~ 12.6V = 100%)
    soc = (voltage - 10.5) / (12.6 - 10.5) * 100.0
    return max(0.0, min(100.0, soc))

if __name__ == "__main__":
    init_ina226()
    print("=== INA226 3S2P 배터리 모니터링 시작 (Ctrl+C로 종료) ===")
    try:
        while True:
            v, i, p = read_voltage_current()
            soc = calc_3s_soc(v)
            state = "충전중" if i < -0.05 else "방전중"

            print(f"[{state}] 전압: {v:6.2f} V | 전류: {i:+6.3f} A | 전력: {p:5.2f} W | 잔량: {soc:5.1f}%")

            if v <= 10.5:
                print("[긴급 경고] 3S2P 배터리 10.5V 이하 도달! 즉시 시스템을 종료하세요.")

            time.sleep(1.0)
    except KeyboardInterrupt:
        bus.close()
        print("\n모니터링 종료")