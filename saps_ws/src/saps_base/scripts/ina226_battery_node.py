#!/usr/bin/env python3
import subprocess
import time
import smbus2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from geometry_msgs.msg import Twist


class INA226BatteryNode(Node):
    def __init__(self):
        super().__init__('ina226_battery_node')

        # --- ROS 2 파라미터 선언 ---
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_addr', 0x41)
        self.declare_parameter('shunt_ohms', 0.01)
        self.declare_parameter('voltage_scale', 0.945068)
        self.declare_parameter('full_voltage', 12.6)
        self.declare_parameter('warn_voltage', 10.8)
        self.declare_parameter('cutoff_voltage', 10.5)
        self.declare_parameter('battery_capacity_ah', 7.0)  # 3500mAh * 2P = 7.0Ah
        self.declare_parameter('enable_auto_shutdown', True)

        self.i2c_bus = self.get_parameter('i2c_bus').value
        self.i2c_addr = self.get_parameter('i2c_addr').value
        self.shunt_ohms = self.get_parameter('shunt_ohms').value
        self.voltage_scale = self.get_parameter('voltage_scale').value
        self.full_v = self.get_parameter('full_voltage').value
        self.warn_v = self.get_parameter('warn_voltage').value
        self.cutoff_v = self.get_parameter('cutoff_voltage').value
        self.capacity_ah = self.get_parameter('battery_capacity_ah').value
        self.enable_shutdown = self.get_parameter('enable_auto_shutdown').value

        # --- INA226 레지스터 정의 ---
        self.REG_CONFIG = 0x00
        self.REG_SHUNT_VOLT = 0x01
        self.REG_BUS_VOLT = 0x02

        # --- 퍼블리셔 설정 ---
        self.bat_pub = self.create_publisher(BatteryState, '/jetson/battery_state', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # --- 내부 상태 변수 ---
        self.low_voltage_count = 0
        self.shutdown_triggered = False

        # --- I2C 초기화 ---
        try:
            self.bus = smbus2.SMBus(self.i2c_bus)
            self._init_ina226()
            self.get_logger().info(
                f'INA226 초기화 완료 (Bus: {self.i2c_bus}, Addr: {hex(self.i2c_addr)}, '
                f'Shunt: {self.shunt_ohms}Ω, Scale: {self.voltage_scale})'
            )
        except Exception as e:
            self.get_logger().error(f'INA226 초기화 실패: {e}')
            raise e

        # 1Hz(1초 주기) 배터리 상태 측정 및 발행 타이머
        self.timer = self.create_timer(1.0, self.timer_callback)

    def _init_ina226(self):
        # 16샘플링 평균, 변환시간 1.1ms, 연속 측정 모드 (0x4527)
        config = 0x4527
        self.bus.write_i2c_block_data(
            self.i2c_addr, self.REG_CONFIG, [(config >> 8) & 0xFF, config & 0xFF]
        )

    def _read_signed_16(self, reg):
        data = self.bus.read_i2c_block_data(self.i2c_addr, reg, 2)
        val = (data[0] << 8) | data[1]
        return val - 65536 if val > 32767 else val

    def _read_sensor(self):
        # 버스 전압 (V)
        v_data = self.bus.read_i2c_block_data(self.i2c_addr, self.REG_BUS_VOLT, 2)
        raw_bus = (v_data[0] << 8) | v_data[1]
        voltage = raw_bus * 0.00125 * self.voltage_scale

        # 션트 전압 기반 전류 (A) - 방전 시 양수(+)가 읽히므로 표준 BatteryState 규격(방전: 음수)에 맞춤
        raw_shunt = self._read_signed_16(self.REG_SHUNT_VOLT)
        discharge_current = (raw_shunt * 0.0000025) / self.shunt_ohms
        ros_current = -discharge_current  # ROS BatteryState 표준: 방전(-), 충전(+)

        # 잔량 비율 (0.0 ~ 1.0)
        percentage = (voltage - self.cutoff_v) / (self.full_v - self.cutoff_v)
        percentage = max(0.0, min(1.0, percentage))

        return voltage, ros_current, discharge_current, percentage

    def timer_callback(self):
        try:
            voltage, ros_current, discharge_current, percentage = self._read_sensor()
        except Exception as e:
            self.get_logger().warn(f'I2C 읽기 일시 오류 (다음 주기 재시도): {e}')
            return

        # 표준 BatteryState 메시지 구성
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'jetson_battery_link'
        msg.voltage = float(voltage)
        msg.current = float(ros_current)
        msg.charge = float(self.capacity_ah * percentage)
        msg.capacity = float(self.capacity_ah)
        msg.design_capacity = float(self.capacity_ah)
        msg.percentage = float(percentage)
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        msg.present = True

        # 충·방전 상태 판별
        if discharge_current < -0.05:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        elif discharge_current > 0.05:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        else:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING

        # 배터리 건강 상태(Health) 판별
        if voltage <= self.cutoff_v:
            msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_DEAD
        elif voltage <= self.warn_v:
            msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE
        else:
            msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD

        self.bat_pub.publish(msg)

        # 전압 임계치 감시 로직
        if voltage <= self.cutoff_v:
            self.low_voltage_count += 1
            self.get_logger().error(
                f'[긴급 저전압] 현재 전압 {voltage:.2f}V <= {self.cutoff_v}V '
                f'({self.low_voltage_count}/5초 지속)'
            )
            # 순간 부하 전압 강하(Sag) 오작동 방지를 위해 5초 연속 유지 시 안전 종료 실행
            if self.low_voltage_count >= 5 and not self.shutdown_triggered:
                self._trigger_safe_shutdown(voltage)
        else:
            self.low_voltage_count = 0
            if voltage <= self.warn_v:
                self.get_logger().warn(
                    f'[배터리 경고] 잔량 부족: {voltage:.2f}V ({percentage * 100.0:.1f}%)'
                )

    def _trigger_safe_shutdown(self, voltage):
        self.shutdown_triggered = True
        self.get_logger().fatal(
            f'배터리 한계 전압({voltage:.2f}V) 도달! 로버 정지 명령 전송 후 젯슨을 안전 종료합니다.'
        )
        # 1. 로버 바퀴 긴급 정지 토픽 발행
        stop_msg = Twist()
        for _ in range(5):
            self.cmd_vel_pub.publish(stop_msg)
            time.sleep(0.05)

        # 2. OS 안전 종료 실행
        if self.enable_shutdown:
            subprocess.run(['sudo', 'shutdown', '-h', 'now'], check=False)

    def destroy_node(self):
        if hasattr(self, 'bus'):
            self.bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = INA226BatteryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()