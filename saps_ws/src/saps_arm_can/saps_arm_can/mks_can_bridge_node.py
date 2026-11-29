#!/usr/bin/env python3
"""
MKS SERVO42D / SERVO57D 6-DOF Robotic Arm CAN Bridge Node (User Manual V1.0.9)

Features:
- SocketCAN (can0, 500kbps, 11-bit standard ID, Big-Endian, SUM-8 CRC)
- Startup auto-enable (0xF3 0x01) for J1~J6 (CAN ID 0x01~0x06)
- 30Hz multi-turn cumulative encoder polling (0x31, int48_t) -> /arm/joint_states
- Absolute position control subscriber (/arm/joint_commands -> 0xF5, int24_t)
- Safety & utility Trigger services:
  * /arm/estop    (0xF7 emergency stop)
  * /arm/disable  (0xF3 0x00 release motor torque)
  * /arm/set_zero (0x92 set current position as 0 origin)
"""

import json
import math
import os
import threading
import time
from typing import Dict, List, Optional

import can
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory


class MksCanBridgeNode(Node):
    # MKS CAN Command Definitions (V1.0.9)
    CMD_READ_ENCODER_CARRY = 0x31  # Read cumulative multi-turn encoder (int48_t)
    CMD_RELEASE_STALL = 0x3D       # Release stall protection (clogging protection)
    CMD_SET_ZERO = 0x92            # Set current position to zero
    CMD_ENABLE = 0xF3              # Motor enable (0x01) / disable (0x00)
    CMD_ABS_POSITION = 0xF5        # Absolute coordinate motion by axis (int24_t)
    CMD_EMERGENCY_STOP = 0xF7      # Emergency stop

    INT24_MIN = -8388607
    INT24_MAX = 8388607

    def __init__(self) -> None:
        super().__init__('mks_can_bridge_node')

        # 1. Declare ROS 2 Parameters
        self.declare_parameter('can_interface', 'can1')
        self.declare_parameter('can_bitrate', 500000)
        self.declare_parameter('poll_rate_hz', 30.0)
        self.declare_parameter('rx_timeout_sec', 0.003)
        self.declare_parameter('encoder_cpr', 16384)
        self.declare_parameter('default_acc', 20)
        self.declare_parameter('joint_accs', [15, 25, 25, 30, 30, 15])
        self.declare_parameter('auto_enable_on_startup', True)
        self.declare_parameter('use_fake_hardware', False)
        self.declare_parameter('persist_joint_state', False)
        self.declare_parameter(
            'state_cache_file',
            '/home/a/saps_robot/saps_ws/src/saps_arm_can/config/saps_arm_last_pose.json'
        )

        self.declare_parameter(
            'joint_names',
            ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        )
        self.declare_parameter('can_ids', [1, 2, 3, 4, 5, 6])
        self.declare_parameter('gear_ratios', [20.0, 30.0, 30.0, 20.0, 20.0, 1.0])
        self.declare_parameter('directions', [1, -1, 1, -1, 1, 1])
        self.declare_parameter('max_rpms', [80, 300, 300, 300, 300, 40])

        # 2. Load Parameters
        self.can_interface: str = self.get_parameter('can_interface').value
        self.can_bitrate: int = int(self.get_parameter('can_bitrate').value)
        self.poll_rate_hz: float = float(self.get_parameter('poll_rate_hz').value)
        self.rx_timeout_sec: float = float(self.get_parameter('rx_timeout_sec').value)
        self.encoder_cpr: int = int(self.get_parameter('encoder_cpr').value)
        self.default_acc: int = max(0, min(255, int(self.get_parameter('default_acc').value)))
        self.joint_accs: List[int] = [max(0, min(255, int(x))) for x in self.get_parameter('joint_accs').value]
        self.auto_enable: bool = bool(self.get_parameter('auto_enable_on_startup').value)
        self.use_fake_hardware: bool = bool(self.get_parameter('use_fake_hardware').value)
        self.persist_joint_state: bool = bool(self.get_parameter('persist_joint_state').value)
        self.state_cache_file: str = str(self.get_parameter('state_cache_file').value)

        self.joint_names: List[str] = list(self.get_parameter('joint_names').value)
        self.can_ids: List[int] = [int(x) for x in self.get_parameter('can_ids').value]
        self.gear_ratios: List[float] = [float(x) for x in self.get_parameter('gear_ratios').value]
        self.directions: List[int] = [1 if int(x) >= 0 else -1 for x in self.get_parameter('directions').value]
        self.max_rpms: List[int] = [max(1, min(3000, int(x))) for x in self.get_parameter('max_rpms').value]

        self.num_joints = len(self.joint_names)
        if not (
            len(self.can_ids) == self.num_joints
            and len(self.gear_ratios) == self.num_joints
            and len(self.directions) == self.num_joints
            and len(self.max_rpms) == self.num_joints
        ):
            raise ValueError('Length mismatch among joint_names, can_ids, gear_ratios, directions, max_rpms!')

        self.joint_name_to_idx: Dict[str, int] = {
            name: idx for idx, name in enumerate(self.joint_names)
        }

        # Internal state cache & software zero-offset (persisted across motor power cycles)
        self.current_positions_rad: List[float] = [0.0] * self.num_joints
        self.current_velocities_rad_s: List[float] = [0.0] * self.num_joints
        self.joint_offsets_rad: List[float] = [0.0] * self.num_joints
        self.motors_enabled: bool = False
        self.last_saved_positions_rad: List[float] = [0.0] * self.num_joints
        self.last_save_time: float = 0.0
        self.last_poll_timestamps: List[float] = [0.0] * self.num_joints
        self.fake_gripper_pos_rad: float = 0.60
        self.can_lock = threading.Lock()
        self.bus: Optional[can.BusABC] = None

        # 3. Initialize SocketCAN Bus (skip if simulation / fake hardware mode)
        if not self.use_fake_hardware:
            self._connect_can_bus()
        else:
            self.get_logger().info('Running in FAKE HARDWARE (Simulation) mode — no SocketCAN required.')

        # 4. Publishers, Subscribers, Services
        self.joint_state_pub = self.create_publisher(JointState, '/arm/joint_states', 10)
        self.joint_cmd_sub = self.create_subscription(
            JointState,
            '/arm/joint_commands',
            self.joint_command_callback,
            10
        )
        if self.use_fake_hardware:
            self.fake_gripper_sub = self.create_subscription(
                JointTrajectory,
                '/joint_trajectory_controller/joint_trajectory',
                self.fake_gripper_callback,
                10
            )

        self.estop_srv = self.create_service(Trigger, '/arm/estop', self.handle_estop)
        self.enable_srv = self.create_service(Trigger, '/arm/enable', self.handle_enable)
        self.disable_srv = self.create_service(Trigger, '/arm/disable', self.handle_disable)
        self.set_zero_srv = self.create_service(Trigger, '/arm/set_zero', self.handle_set_zero)

        # 5. Auto-enable motors on startup & restore persisted pose offsets
        if self.bus is not None:
            if self.auto_enable:
                self.enable_all_motors(True, sync_coordinates=False)
            if self.persist_joint_state:
                self._restore_persisted_offsets()

        # 6. Start 30Hz Encoder Polling & JointState Publisher Timer
        timer_period = 1.0 / max(1.0, self.poll_rate_hz)
        self.poll_timer = self.create_timer(timer_period, self.poll_and_publish_loop)

        self.get_logger().info(
            f'MKS CAN Bridge Node started on {self.can_interface} ({self.can_bitrate} bps) | '
            f'Joints: {self.joint_names} | Gear Ratios: {self.gear_ratios}'
        )

    # =========================================================================
    # CAN Protocol Helpers (SUM-8 CRC & Big-Endian Packing)
    # =========================================================================
    @staticmethod
    def calc_crc(can_id: int, payload: List[int]) -> int:
        """Calculate SUM-8 checksum: (CAN_ID + Byte1 + ... + Byte(n-1)) & 0xFF."""
        return (can_id + sum(payload)) & 0xFF

    def _connect_can_bus(self) -> None:
        try:
            self.bus = can.interface.Bus(
                channel=self.can_interface,
                interface='socketcan',
                bitrate=self.can_bitrate
            )
            self.get_logger().info(f'Connected to SocketCAN interface "{self.can_interface}".')
        except Exception as exc:
            self.bus = None
            self.get_logger().error(
                f'Failed to open SocketCAN "{self.can_interface}": {exc}. '
                f'Make sure interface is up: sudo ip link set {self.can_interface} type can bitrate {self.can_bitrate} up'
            )

    def _flush_rx_buffer(self) -> None:
        """Drain any stale frames in the SocketCAN receive buffer."""
        if self.bus is None:
            return
        try:
            while self.bus.recv(timeout=0.0) is not None:
                pass
        except Exception:
            pass

    def _send_frame(self, can_id: int, payload_without_crc: List[int]) -> bool:
        """Append SUM-8 CRC and transmit a standard 11-bit CAN frame with ENOBUFS retry."""
        if self.bus is None:
            return False
        crc = self.calc_crc(can_id, payload_without_crc)
        data = bytes(payload_without_crc + [crc])
        msg = can.Message(
            arbitration_id=can_id,
            data=data,
            is_extended_id=False
        )
        for attempt in range(4):
            try:
                self.bus.send(msg, timeout=0.01)
                return True
            except can.CanOperationError as exc:
                if 'No buffer space' in str(exc) or getattr(exc, 'error_code', None) == 105:
                    time.sleep(0.002)
                    continue
                self.get_logger().warn(f'[CAN ID 0x{can_id:02X}] TX error: {exc}', throttle_duration_sec=2.0)
                return False
            except Exception as exc:
                self.get_logger().warn(f'[CAN ID 0x{can_id:02X}] TX error: {exc}', throttle_duration_sec=2.0)
                return False
        return False

    def _query_frame(self, can_id: int, cmd_byte: int, expected_dlc: int) -> Optional[bytes]:
        """Transmit a query command and wait up to rx_timeout_sec for the matching reply."""
        if self.bus is None:
            return None
        with self.can_lock:
            self._flush_rx_buffer()
            if not self._send_frame(can_id, [cmd_byte]):
                return None

            deadline = time.monotonic() + self.rx_timeout_sec
            while time.monotonic() < deadline:
                remaining = max(0.0001, deadline - time.monotonic())
                try:
                    rx_msg = self.bus.recv(timeout=remaining)
                except Exception as exc:
                    self.get_logger().warn(
                        f'[CAN ID 0x{can_id:02X}] RX exception: {exc}',
                        throttle_duration_sec=2.0
                    )
                    return None

                if rx_msg is None:
                    break

                if (
                    rx_msg.arbitration_id == can_id
                    and len(rx_msg.data) == expected_dlc
                    and rx_msg.data[0] == cmd_byte
                ):
                    expected_crc = self.calc_crc(can_id, list(rx_msg.data[:-1]))
                    if rx_msg.data[-1] == expected_crc:
                        return bytes(rx_msg.data)
                    else:
                        self.get_logger().warn(
                            f'[CAN ID 0x{can_id:02X}] CRC mismatch on cmd 0x{cmd_byte:02X} '
                            f'(got 0x{rx_msg.data[-1]:02X}, expected 0x{expected_crc:02X})',
                            throttle_duration_sec=2.0
                        )
            return None

    # =========================================================================
    # MKS Command Builders (0x31, 0xF5, 0xF3, 0x92, 0xF7)
    # =========================================================================
    def read_encoder_carry(self, idx: int) -> Optional[int]:
        """
        Command 0x31: Read cumulative multi-turn encoder value (int48_t).
        TX (DLC=2): [0x31, CRC]
        RX (DLC=8): [0x31, b2, b3, b4, b5, b6, b7, CRC]
        """
        can_id = self.can_ids[idx]
        rx_data = self._query_frame(can_id, self.CMD_READ_ENCODER_CARRY, expected_dlc=8)
        if rx_data is None:
            return None
        return int.from_bytes(rx_data[1:7], byteorder='big', signed=True)

    def send_abs_position(
        self,
        idx: int,
        target_rad: float,
        speed_rpm: Optional[int] = None,
        acc: Optional[int] = None
    ) -> bool:
        """
        Command 0xF5: Absolute position motion control by axis.
        TX (DLC=8): [0xF5, speed_hi, speed_lo, acc, axis_b2, axis_b1, axis_b0, CRC]
        """
        can_id = self.can_ids[idx]
        gear = self.gear_ratios[idx]
        direction = self.directions[idx]
        max_rpm = self.max_rpms[idx]

        rpm = max_rpm if speed_rpm is None else max(1, min(max_rpm, int(speed_rpm)))
        default_j_acc = self.joint_accs[idx] if idx < len(self.joint_accs) else self.default_acc
        acc_val = default_j_acc if acc is None else max(0, min(255, int(acc)))

        # Convert joint target radians -> motor cumulative encoder counts (int24_t)
        # Apply software offset so power-cycled motors move relative to true world zero
        hw_target_rad = target_rad - self.joint_offsets_rad[idx]
        counts_per_joint_rad = (self.encoder_cpr * gear) / (2.0 * math.pi)
        target_counts = int(round(direction * hw_target_rad * counts_per_joint_rad))
        target_counts = max(self.INT24_MIN, min(self.INT24_MAX, target_counts))

        speed_bytes = rpm.to_bytes(2, byteorder='big', signed=False)
        axis_bytes = target_counts.to_bytes(3, byteorder='big', signed=True)

        payload = [
            self.CMD_ABS_POSITION,
            speed_bytes[0],
            speed_bytes[1],
            acc_val,
            axis_bytes[0],
            axis_bytes[1],
            axis_bytes[2],
        ]
        with self.can_lock:
            return self._send_frame(can_id, payload)

    def enable_all_motors(self, enable: bool, sync_coordinates: bool = True) -> bool:
        """
        Command 0x3D + 0xF3 (+ 0x92 sync): Release stall protection and Enable (0x01) or Disable (0x00) all 6 motors.
        CRITICAL MKS FIRMWARE FIX:
        When motors are disabled (0xF3 0x00) and moved by hand, the MKS magnetic encoder (0x31) updates,
        but the MKS internal 0xF5 command coordinate stays frozen at the pre-disable position!
        By reading the true 0x31 angle first, storing it in `self.joint_offsets_rad`, and sending `0x92`
        (Set Zero) upon re-enabling, we force the MKS internal 0xF5 coordinate to re-align with the
        physical shaft while preserving the exact world joint angle!
        """
        state_byte = 0x01 if enable else 0x00
        all_ok = True

        if enable and sync_coordinates:
            for idx in range(self.num_joints):
                enc_val = self.read_encoder_carry(idx)
                if enc_val is not None:
                    gear = self.gear_ratios[idx]
                    direction = self.directions[idx]
                    hw_rad = direction * (enc_val / (self.encoder_cpr * gear)) * (2.0 * math.pi)
                    self.current_positions_rad[idx] = hw_rad + self.joint_offsets_rad[idx]

        with self.can_lock:
            for idx, can_id in enumerate(self.can_ids):
                if enable:
                    self._send_frame(can_id, [self.CMD_RELEASE_STALL])
                    time.sleep(0.002)
                ok = self._send_frame(can_id, [self.CMD_ENABLE, state_byte])
                all_ok = all_ok and ok
                time.sleep(0.002)
                if enable and sync_coordinates:
                    # Sync MKS internal 0xF5 pulse axis to 0 at current shaft position,
                    # and shift the true world angle into software offset!
                    self._send_frame(can_id, [self.CMD_SET_ZERO])
                    self.joint_offsets_rad[idx] = self.current_positions_rad[idx]
                    time.sleep(0.002)

        self.motors_enabled = enable
        return all_ok

    def set_zero_all_motors(self) -> bool:
        """Command 0x92: Set current position as zero origin for all 6 motors and clear software offsets."""
        all_ok = True
        with self.can_lock:
            for idx, can_id in enumerate(self.can_ids):
                ok = self._send_frame(can_id, [self.CMD_SET_ZERO])
                all_ok = all_ok and ok
                self.joint_offsets_rad[idx] = 0.0
                self.current_positions_rad[idx] = 0.0
                self.current_velocities_rad_s[idx] = 0.0
                time.sleep(0.002)
        self._save_persisted_state(force=True)
        return all_ok

    def _restore_persisted_offsets(self) -> None:
        """
        Restore true absolute joint angles from disk on startup.
        Whether the motors were power-cycled (hardware encoder reset to ~0) or the bridge node
        was restarted, `offset = saved_angle - current_hw_angle` seamlessly recovers the pose.
        """
        if not os.path.exists(self.state_cache_file):
            return
        try:
            with open(self.state_cache_file, 'r', encoding='utf-8') as f:
                data = json.load(f)
            saved_positions = data.get('positions_rad', [])
            if len(saved_positions) != self.num_joints:
                return

            restored_info = []
            for idx in range(self.num_joints):
                enc_val = self.read_encoder_carry(idx)
                saved_rad = float(saved_positions[idx])
                if enc_val is not None:
                    gear = self.gear_ratios[idx]
                    direction = self.directions[idx]
                    hw_rad = direction * (enc_val / (self.encoder_cpr * gear)) * (2.0 * math.pi)
                    self.joint_offsets_rad[idx] = saved_rad - hw_rad
                    self.current_positions_rad[idx] = saved_rad
                else:
                    self.joint_offsets_rad[idx] = saved_rad
                    self.current_positions_rad[idx] = saved_rad
                restored_info.append(
                    f'{self.joint_names[idx]}={math.degrees(saved_rad):+.1f}° '
                    f'(offset {math.degrees(self.joint_offsets_rad[idx]):+.1f}°)'
                )
            self.last_saved_positions_rad = list(self.current_positions_rad)
            self.get_logger().info(
                f'Restored persisted joint angles from {self.state_cache_file}: '
                f'[{", ".join(restored_info)}]'
            )
        except Exception as exc:
            self.get_logger().warn(f'Failed to restore persisted joint state: {exc}')

    def _save_persisted_state(self, force: bool = False) -> None:
        """Save current absolute joint angles to disk when changed or forced."""
        if not self.persist_joint_state or self.use_fake_hardware:
            return
        now_t = time.monotonic()
        if not force:
            if now_t - self.last_save_time < 0.5:
                return
            max_diff = max(
                abs(a - b) for a, b in zip(self.current_positions_rad, self.last_saved_positions_rad)
            )
            if max_diff < math.radians(0.2):
                return

        try:
            os.makedirs(os.path.dirname(self.state_cache_file), exist_ok=True)
            tmp_path = self.state_cache_file + '.tmp'
            payload = {
                'timestamp': time.time(),
                'joint_names': self.joint_names,
                'positions_rad': [round(float(x), 6) for x in self.current_positions_rad],
                'positions_deg': [round(math.degrees(float(x)), 2) for x in self.current_positions_rad],
            }
            with open(tmp_path, 'w', encoding='utf-8') as f:
                json.dump(payload, f, indent=2)
            os.replace(tmp_path, self.state_cache_file)
            self.last_saved_positions_rad = list(self.current_positions_rad)
            self.last_save_time = now_t
        except Exception as exc:
            self.get_logger().warn(f'Failed to save joint state cache: {exc}', throttle_duration_sec=5.0)

    def estop_all_motors(self) -> bool:
        """Command 0xF7: Immediate emergency stop for all 6 motors."""
        all_ok = True
        with self.can_lock:
            for can_id in self.can_ids:
                ok = self._send_frame(can_id, [self.CMD_EMERGENCY_STOP])
                all_ok = all_ok and ok
        return all_ok

    # =========================================================================
    # ROS 2 Callbacks (30Hz Polling, Command Subscriber, Services)
    # =========================================================================
    def poll_and_publish_loop(self) -> None:
        if not self.use_fake_hardware:
            if self.bus is None:
                self._connect_can_bus()
                return

            now_mono = time.monotonic()
            for idx in range(self.num_joints):
                try:
                    enc_val = self.read_encoder_carry(idx)
                    if enc_val is not None:
                        gear = self.gear_ratios[idx]
                        direction = self.directions[idx]
                        hw_rad = direction * (enc_val / (self.encoder_cpr * gear)) * (2.0 * math.pi)
                        new_rad = hw_rad + self.joint_offsets_rad[idx]

                        prev_t = self.last_poll_timestamps[idx]
                        if prev_t > 0.0 and (now_mono - prev_t) > 1e-4:
                            self.current_velocities_rad_s[idx] = (new_rad - self.current_positions_rad[idx]) / (now_mono - prev_t)
                        self.current_positions_rad[idx] = new_rad
                        self.last_poll_timestamps[idx] = now_mono
                except Exception as exc:
                    self.get_logger().warn(
                        f'Error polling joint {self.joint_names[idx]}: {exc}',
                        throttle_duration_sec=2.0
                    )
            self._save_persisted_state(force=False)

        # Publish /arm/joint_states (MoveIt 2 & joint_state_publisher compatible)
        js_msg = JointState()
        js_msg.header.stamp = self.get_clock().now().to_msg()
        if self.use_fake_hardware:
            js_msg.name = list(self.joint_names) + ['gripper_left_joint']
            js_msg.position = list(self.current_positions_rad) + [self.fake_gripper_pos_rad]
            js_msg.velocity = list(self.current_velocities_rad_s) + [0.0]
            js_msg.effort = [0.0] * (self.num_joints + 1)
        else:
            js_msg.name = list(self.joint_names)
            js_msg.position = list(self.current_positions_rad)
            js_msg.velocity = list(self.current_velocities_rad_s)
            js_msg.effort = [0.0] * self.num_joints
        self.joint_state_pub.publish(js_msg)

    def fake_gripper_callback(self, msg: JointTrajectory) -> None:
        if 'gripper_left_joint' in msg.joint_names and msg.points:
            idx = msg.joint_names.index('gripper_left_joint')
            if idx < len(msg.points[-1].positions):
                self.fake_gripper_pos_rad = float(msg.points[-1].positions[idx])
                self.get_logger().info(f'[SIM GRIPPER] gripper_left_joint -> {self.fake_gripper_pos_rad:+.3f} rad')

    def joint_command_callback(self, msg: JointState) -> None:
        if self.use_fake_hardware:
            if msg.name:
                for i, name in enumerate(msg.name):
                    if name in self.joint_name_to_idx and i < len(msg.position):
                        idx = self.joint_name_to_idx[name]
                        self.current_positions_rad[idx] = float(msg.position[i])
                    elif name == 'gripper_left_joint' and i < len(msg.position):
                        self.fake_gripper_pos_rad = float(msg.position[i])
            else:
                count = min(self.num_joints, len(msg.position))
                for idx in range(count):
                    self.current_positions_rad[idx] = float(msg.position[idx])
            return

        if self.bus is None:
            self.get_logger().warn('CAN bus not connected; ignoring /arm/joint_commands', throttle_duration_sec=2.0)
            return

        # Automatically re-enable motor torque & clear stall/position error if motors were disabled (--disable)
        if not self.motors_enabled:
            self.get_logger().info('Auto-enabling motors (0xF3 0x01) before executing motion command...')
            self.enable_all_motors(True)
            time.sleep(0.01)

        # Case 1: Named joints provided
        if msg.name:
            for i, name in enumerate(msg.name):
                if name not in self.joint_name_to_idx or i >= len(msg.position):
                    continue
                idx = self.joint_name_to_idx[name]
                target_rad = float(msg.position[i])
                speed_rpm = None
                if i < len(msg.velocity) and msg.velocity[i] > 0.0:
                    # Convert joint rad/s -> motor shaft RPM
                    joint_rpm = (msg.velocity[i] * 60.0) / (2.0 * math.pi)
                    speed_rpm = int(round(joint_rpm * self.gear_ratios[idx]))
                acc_val = None
                if i < len(msg.effort) and msg.effort[i] > 0.0:
                    acc_val = int(msg.effort[i])
                self.get_logger().info(
                    f'[CMD] Joint {name} (ID {self.can_ids[idx]}) -> Target: {math.degrees(target_rad):+.2f}° ({target_rad:+.4f} rad)'
                )
                self.send_abs_position(idx, target_rad, speed_rpm=speed_rpm, acc=acc_val)
        # Case 2: Unnamed 6-element position array
        else:
            count = min(self.num_joints, len(msg.position))
            for idx in range(count):
                target_rad = float(msg.position[idx])
                speed_rpm = None
                if idx < len(msg.velocity) and msg.velocity[idx] > 0.0:
                    joint_rpm = (msg.velocity[idx] * 60.0) / (2.0 * math.pi)
                    speed_rpm = int(round(joint_rpm * self.gear_ratios[idx]))
                acc_val = None
                if idx < len(msg.effort) and msg.effort[idx] > 0.0:
                    acc_val = int(msg.effort[idx])
                self.get_logger().info(
                    f'[CMD] Joint {self.joint_names[idx]} (ID {self.can_ids[idx]}) -> Target: {math.degrees(target_rad):+.2f}° ({target_rad:+.4f} rad)'
                )
                self.send_abs_position(idx, target_rad, speed_rpm=speed_rpm, acc=acc_val)

    def handle_estop(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        ok = self.estop_all_motors()
        response.success = ok
        response.message = 'Emergency stop (0xF7) sent to all 6 joints.' if ok else 'Failed to send estop on CAN bus.'
        self.get_logger().warn(response.message)
        return response

    def handle_enable(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        ok = self.enable_all_motors(True)
        response.success = ok
        response.message = 'All 6 motors enabled (0xF3 0x01).' if ok else 'Failed to enable motors on CAN bus.'
        self.get_logger().info(response.message)
        return response

    def handle_disable(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        ok = self.enable_all_motors(False)
        response.success = ok
        response.message = 'All 6 motors disabled (0xF3 0x00).' if ok else 'Failed to disable motors on CAN bus.'
        self.get_logger().info(response.message)
        return response

    def handle_set_zero(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        ok = self.set_zero_all_motors()
        response.success = ok
        response.message = 'Current position set as zero origin (0x92) for all 6 joints.' if ok else 'Failed to set zero origin.'
        self.get_logger().info(response.message)
        return response

    def destroy_node(self) -> None:
        self._save_persisted_state(force=True)
        if self.bus is not None:
            try:
                self.bus.shutdown()
            except Exception:
                pass
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MksCanBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
