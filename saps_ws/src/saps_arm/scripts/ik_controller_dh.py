#!/usr/bin/env python3
"""PointStamped target -> analytical IK -> JointTrajectory.

Robot model (standard DH):
    T1(theta=q0/2,           d=0.095, a=0.0,    alpha=+pi/2)
    T2(theta=q1+pi/2,        d=0.0,   a=0.244,  alpha=0)
    T3(theta=-q2-pi/2,       d=0.0,   a=0.1628, alpha=0)
    T4(theta=-q3,            d=0.0,   a=0.087,  alpha=-pi/2)
    T5(theta=joint4,          d=0.02,  a=0.0,    alpha=0)

joint4 is assumed to rotate the gripper about the final z4/tool axis.
Because the tool offset is also along z4, joint4 changes tool roll but
does not change the target XYZ position. PointStamped contains no
orientation, so this node preserves the current joint4 value.
"""

from __future__ import annotations

import math
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class DhIkController(Node):
    def __init__(self) -> None:
        super().__init__('dh_ik_controller')

        # -------------------------
        # ROS parameters
        # -------------------------
        self.declare_parameter('target_topic', '/arm/ik_target')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('joint_state_topic', '/joint_states')
        self.declare_parameter(
            'trajectory_topic',
            '/joint_trajectory_controller/joint_trajectory'
        )

        # Coordinate conversion applied to the incoming PointStamped.
        self.declare_parameter('x_sign', 1.0)
        self.declare_parameter('y_sign', 1.0)
        self.declare_parameter('z_sign', 1.0)
        self.declare_parameter('x_offset', 0.0)
        self.declare_parameter('y_offset', 0.0)
        self.declare_parameter('z_offset', 0.0)

        # DH lengths [m].
        self.declare_parameter('d1', 0.095)
        self.declare_parameter('a2', 0.244)
        self.declare_parameter('a3', 0.1628)
        self.declare_parameter('a4', 0.087)
        # d4 is zero because the measured 2 cm displacement is not along z3.
        # It is a fixed offset along the final gripper z4 axis.
        self.declare_parameter('d4', 0.0)
        self.declare_parameter('tool_z', 0.02)

        # Since PointStamped has no orientation, search tool pitch automatically.
        # phi = theta2 + theta3 + theta4 = q1 - q2 - q3.
        self.declare_parameter('pitch_min_deg', -90.0)
        self.declare_parameter('pitch_max_deg', 90.0)
        self.declare_parameter('pitch_step_deg', 1.0)
        self.declare_parameter('preferred_pitch_deg', -80.0)

        self.declare_parameter('move_time', 1.0)
        self.declare_parameter('fk_error_tolerance', 1.0e-6)

        # PointStamped has no roll/orientation information. Therefore joint4
        # cannot be solved from XYZ alone. Preserve its current value by default.
        self.declare_parameter('hold_current_joint4', True)
        self.declare_parameter('default_joint4_value', 0.0)
        self.declare_parameter('joint4_sign', 1.0)
        self.declare_parameter('joint4_offset', 0.0)

        # Preserve the current gripper opening when JointState contains it.
        self.declare_parameter('hold_current_gripper', True)
        self.declare_parameter('default_gripper_value', 0.2)

        # Motor-space joint limits [rad].
        self.declare_parameter('joint0_min', -1.5708)
        self.declare_parameter('joint0_max', 1.5708)
        self.declare_parameter('joint1_min', -1.5708)
        self.declare_parameter('joint1_max', 0.7854)
        self.declare_parameter('joint2_min', -1.5708)
        self.declare_parameter('joint2_max', 1.5708)
        self.declare_parameter('joint3_min', -1.5708)
        self.declare_parameter('joint3_max', 1.5708)
        self.declare_parameter('joint4_min', -3.1416)
        self.declare_parameter('joint4_max', 3.1416)

        self.target_topic = str(self.get_parameter('target_topic').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        joint_state_topic = str(self.get_parameter('joint_state_topic').value)
        trajectory_topic = str(self.get_parameter('trajectory_topic').value)

        self.x_sign = float(self.get_parameter('x_sign').value)
        self.y_sign = float(self.get_parameter('y_sign').value)
        self.z_sign = float(self.get_parameter('z_sign').value)
        self.x_offset = float(self.get_parameter('x_offset').value)
        self.y_offset = float(self.get_parameter('y_offset').value)
        self.z_offset = float(self.get_parameter('z_offset').value)

        self.d1 = float(self.get_parameter('d1').value)
        self.a2 = float(self.get_parameter('a2').value)
        self.a3 = float(self.get_parameter('a3').value)
        self.a4 = float(self.get_parameter('a4').value)
        self.d4 = float(self.get_parameter('d4').value)
        self.tool_z = float(self.get_parameter('tool_z').value)

        self.pitch_min_deg = float(self.get_parameter('pitch_min_deg').value)
        self.pitch_max_deg = float(self.get_parameter('pitch_max_deg').value)
        self.pitch_step_deg = float(self.get_parameter('pitch_step_deg').value)
        self.preferred_pitch_deg = float(
            self.get_parameter('preferred_pitch_deg').value
        )

        self.move_time = float(self.get_parameter('move_time').value)
        self.fk_error_tolerance = float(
            self.get_parameter('fk_error_tolerance').value
        )

        self.hold_current_joint4 = bool(
            self.get_parameter('hold_current_joint4').value
        )
        self.joint4_value = float(
            self.get_parameter('default_joint4_value').value
        )
        self.joint4_sign = float(self.get_parameter('joint4_sign').value)
        self.joint4_offset = float(self.get_parameter('joint4_offset').value)

        self.hold_current_gripper = bool(
            self.get_parameter('hold_current_gripper').value
        )
        self.gripper_value = float(
            self.get_parameter('default_gripper_value').value
        )

        self.joint_limits = [
            (
                float(self.get_parameter('joint0_min').value),
                float(self.get_parameter('joint0_max').value),
            ),
            (
                float(self.get_parameter('joint1_min').value),
                float(self.get_parameter('joint1_max').value),
            ),
            (
                float(self.get_parameter('joint2_min').value),
                float(self.get_parameter('joint2_max').value),
            ),
            (
                float(self.get_parameter('joint3_min').value),
                float(self.get_parameter('joint3_max').value),
            ),
        ]
        self.joint4_limits = (
            float(self.get_parameter('joint4_min').value),
            float(self.get_parameter('joint4_max').value),
        )

        if self.pitch_step_deg <= 0.0:
            raise ValueError('pitch_step_deg must be greater than zero.')

        # -------------------------
        # Publishers / subscribers
        # -------------------------
        self.traj_pub = self.create_publisher(
            JointTrajectory,
            trajectory_topic,
            10,
        )
        self.calc_complete_pub = self.create_publisher(Bool, '/calc_done', 10)

        self.target_sub = self.create_subscription(
            PointStamped,
            self.target_topic,
            self.target_callback,
            10,
        )
        self.joint_state_sub = self.create_subscription(
            JointState,
            joint_state_topic,
            self.joint_state_callback,
            10,
        )

        self.target: Optional[tuple[float, float, float]] = None
        self.current_joints: Optional[tuple[float, float, float, float]] = None

        self.get_logger().info(
            'DH IK controller started | '
            f'target={self.target_topic}, d4={self.d4:.3f}, '
            f'tool_z={self.tool_z:.3f}'
        )

    # ======================================================
    # ROS callbacks
    # ======================================================
    def target_callback(self, msg: PointStamped) -> None:
        # This node assumes the point is already expressed in base_frame.
        # PointStamped is used so frame mismatch can be detected safely.
        source_frame = msg.header.frame_id.strip()
        if source_frame and source_frame != self.base_frame:
            self.get_logger().error(
                f'목표 좌표 frame_id={source_frame} 입니다. '
                f'{self.base_frame} 좌표로 TF 변환한 PointStamped를 입력하세요.'
            )
            return

        x = self.x_sign * msg.point.x + self.x_offset
        y = self.y_sign * msg.point.y + self.y_offset
        z = self.z_sign * msg.point.z + self.z_offset

        if not all(math.isfinite(v) for v in (x, y, z)):
            self.get_logger().error('PointStamped에 NaN 또는 inf가 들어왔습니다.')
            return

        # 수신 즉시 IK 계산 및 궤적 발행
        result = self.auto_pitch_ik(x, y, z)
        if result is None:
            self.calc_complete_pub.publish(Bool(data=False))
            self.get_logger().error(f'유효한 IK 해가 없습니다 | x={x:.4f}, y={y:.4f}, z={z:.4f}')
            return

        q0, q1, q2, q3, pitch_deg, fk_error = result
        positions = [q0, q1, q2, q3, self.joint4_value, self.gripper_value]
        self.publish_trajectory(positions, self.move_time)
        
        self.calc_complete_pub.publish(Bool(data=True))
        self.get_logger().info(
            f'IK OK | pitch={pitch_deg:.1f} deg | FK error={fk_error:.3e} m'
        )

    def joint_state_callback(self, msg: JointState) -> None:
        try:
            q0 = msg.position[msg.name.index('joint0')]
            q1 = msg.position[msg.name.index('joint1')]
            q2 = msg.position[msg.name.index('joint2')]
            q3 = msg.position[msg.name.index('joint3')]
        except (ValueError, IndexError):
            return

        self.current_joints = (q0, q1, q2, q3)

        if self.hold_current_joint4:
            try:
                joint4_index = msg.name.index('joint4')
                joint4 = msg.position[joint4_index]
                if self.joint4_limits[0] <= joint4 <= self.joint4_limits[1]:
                    self.joint4_value = joint4
                else:
                    self.get_logger().warning(
                        f'현재 joint4={joint4:.4f} rad가 제한 범위를 벗어났습니다.'
                    )
            except (ValueError, IndexError):
                pass

        if self.hold_current_gripper:
            try:
                gripper_index = msg.name.index('gripper_left_joint')
                self.gripper_value = msg.position[gripper_index]
            except (ValueError, IndexError):
                pass

    # ======================================================
    # Analytical IK
    # ======================================================
    @staticmethod
    def wrap_angle(angle: float, period: float = 2.0 * math.pi) -> float:
        return (angle + period / 2.0) % period - period / 2.0

    def check_joint_limits(self, joints: tuple[float, float, float, float]) -> bool:
        tolerance = 1.0e-9
        return all(
            lower - tolerance <= value <= upper + tolerance
            for value, (lower, upper) in zip(joints, self.joint_limits)
        )

    def solve_pitch(
        self,
        x: float,
        y: float,
        z: float,
        pitch_rad: float,
    ) -> list[tuple[float, float, float, float, float]]:
        """Return all valid motor-space solutions for one tool pitch.

        pitch_rad is phi, the direction angle of the final a4 link in the
        radial-z plane:
            phi = theta2 + theta3 + theta4 = q1 - q2 - q3
        """
        xy_squared = x * x + y * y
        d4_squared = self.d4 * self.d4
        tolerance = 1.0e-9

        if xy_squared < d4_squared - tolerance:
            return []

        radial_abs = math.sqrt(max(0.0, xy_squared - d4_squared))
        target_azimuth = math.atan2(y, x)
        solutions = []

        # radial_sign=-1 represents the geometrically opposite base branch.
        for radial_sign in (1.0, -1.0):
            radial = radial_sign * radial_abs

            theta1 = target_azimuth + math.atan2(self.d4, radial)
            theta1 = self.wrap_angle(theta1)

            # Remove the final a4 link and optional z4 tool offset.
            wrist_r = (
                radial
                - self.a4 * math.cos(pitch_rad)
                + self.tool_z * math.sin(pitch_rad)
            )
            wrist_z = (
                z
                - self.d1
                - self.a4 * math.sin(pitch_rad)
                - self.tool_z * math.cos(pitch_rad)
            )

            cos_theta3 = (
                wrist_r * wrist_r
                + wrist_z * wrist_z
                - self.a2 * self.a2
                - self.a3 * self.a3
            ) / (2.0 * self.a2 * self.a3)

            if cos_theta3 < -1.0 - tolerance or cos_theta3 > 1.0 + tolerance:
                continue

            cos_theta3 = max(-1.0, min(1.0, cos_theta3))
            sin_abs = math.sqrt(max(0.0, 1.0 - cos_theta3 * cos_theta3))

            for elbow_sign in (1.0, -1.0):
                theta3 = math.atan2(elbow_sign * sin_abs, cos_theta3)
                theta2 = math.atan2(wrist_z, wrist_r) - math.atan2(
                    self.a3 * math.sin(theta3),
                    self.a2 + self.a3 * math.cos(theta3),
                )
                theta4 = pitch_rad - theta2 - theta3

                # DH angles -> actual motor JointState values.
                q0 = self.wrap_angle(2.0 * theta1, 4.0 * math.pi)
                q1 = self.wrap_angle(theta2 - math.pi / 2.0)
                q2 = self.wrap_angle(-theta3 - math.pi / 2.0)
                q3 = self.wrap_angle(-theta4)
                joints = (q0, q1, q2, q3)

                if not self.check_joint_limits(joints):
                    continue

                fk_position = self.fk_position(*joints, self.joint4_value)
                fk_error = float(
                    np.linalg.norm(
                        fk_position - np.array([x, y, z], dtype=float)
                    )
                )

                if fk_error <= self.fk_error_tolerance:
                    solutions.append((*joints, fk_error))

        return solutions

    def auto_pitch_ik(
        self,
        x: float,
        y: float,
        z: float,
    ) -> Optional[tuple[float, float, float, float, float, float]]:
        candidates = []
        pitch = self.pitch_min_deg
        current = self.current_joints or (0.0, 0.0, 0.0, 0.0)

        while pitch <= self.pitch_max_deg + 1.0e-9:
            pitch_rad = math.radians(pitch)

            for q0, q1, q2, q3, fk_error in self.solve_pitch(
                x,
                y,
                z,
                pitch_rad,
            ):
                joints = (q0, q1, q2, q3)
                movement_cost = sum(
                    (candidate - present) ** 2
                    for candidate, present in zip(joints, current)
                )
                pitch_cost = abs(pitch - self.preferred_pitch_deg)

                candidates.append(
                    (
                        pitch_cost,
                        movement_cost,
                        fk_error,
                        q0,
                        q1,
                        q2,
                        q3,
                        pitch,
                    )
                )

            pitch += self.pitch_step_deg

        if not candidates:
            return None

        # First preserve the preferred pitch, then minimize joint movement.
        candidates.sort(key=lambda item: (item[0], item[1], item[2]))
        _, _, fk_error, q0, q1, q2, q3, pitch_deg = candidates[0]
        return q0, q1, q2, q3, pitch_deg, fk_error

    # ======================================================
    # FK used to validate every IK solution
    # ======================================================
    @staticmethod
    def dh_matrix(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
        ct, st = math.cos(theta), math.sin(theta)
        ca, sa = math.cos(alpha), math.sin(alpha)

        return np.array(
            [
                [ct, -st * ca, st * sa, a * ct],
                [st, ct * ca, -ct * sa, a * st],
                [0.0, sa, ca, d],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=float,
        )

    def fk_position(
        self,
        q0: float,
        q1: float,
        q2: float,
        q3: float,
        q4: float = 0.0,
    ) -> np.ndarray:
        t1 = self.dh_matrix(q0 / 2.0, self.d1, 0.0, math.pi / 2.0)
        t2 = self.dh_matrix(q1 + math.pi / 2.0, 0.0, self.a2, 0.0)
        t3 = self.dh_matrix(-q2 - math.pi / 2.0, 0.0, self.a3, 0.0)
        t4 = self.dh_matrix(-q3, self.d4, self.a4, -math.pi / 2.0)

        # joint4 rotates about z4. The 2 cm gripper offset is d5 along
        # the same axis, so q4 changes roll but not the XYZ position.
        theta5 = self.joint4_sign * q4 + self.joint4_offset
        t5 = self.dh_matrix(theta5, self.tool_z, 0.0, 0.0)

        transform = t1 @ t2 @ t3 @ t4 @ t5
        return transform[:3, 3]

    # ======================================================
    # Trajectory output
    # ======================================================
    def publish_trajectory(self, positions: list[float], duration: float) -> None:
        if len(positions) != 6:
            raise ValueError('Trajectory position list must contain six joints.')

        trajectory = JointTrajectory()
        trajectory.joint_names = [
            'joint0',
            'joint1',
            'joint2',
            'joint3',
            'joint4',
            'gripper_left_joint',
        ]

        point = JointTrajectoryPoint()
        point.positions = positions

        safe_duration = max(1.0, float(duration))
        point.time_from_start.sec = int(safe_duration)
        point.time_from_start.nanosec = int(
            round((safe_duration - int(safe_duration)) * 1.0e9)
        )

        # Handle a rounding result of exactly 1 second.
        if point.time_from_start.nanosec >= 1_000_000_000:
            point.time_from_start.sec += 1
            point.time_from_start.nanosec -= 1_000_000_000

        trajectory.points.append(point)
        self.traj_pub.publish(trajectory)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DhIkController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()