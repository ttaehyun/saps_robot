#!/usr/bin/env python3
"""
6-DOF Robotic Arm Forward Kinematics & Calibration Monitor (`fk_calc.py`)

Matches `saps_robot.xacro` 6-DOF MKS CAN arm geometry:
- Base offset (`base_link` -> `arm_base_link`): X = +0.095 m, Y = 0.0 m, Z = +0.080 m
- J1 (Base Yaw, Z-axis):       dZ = +0.098 m
- J2 (Shoulder Pitch, Y-axis): dY = +0.072 m, dZ = +0.052 m (Total Z_J2 = 0.230 m)
- J3 (Elbow Pitch, Y-axis):    dY = -0.072 m, L2 = +0.200 m
- J4 (Forearm Pitch, Y-axis):  dY = +0.0485 m, L3 = +0.200 m
- J5 (Wrist Pitch, Y-axis):    dY = -0.0485 m, L4 = +0.100 m
- J6 (Wrist Roll, Z-axis):     dZ = +0.091 m
- Gripper TCP (`gripper_tcp_link`): dZ = +0.097 m (Total L5 = 0.188 m)
- ToF Sensor (`tof_link`):     dY = +0.001 m, dZ = +0.051 m
"""

import math
from typing import List, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


class FKMonitorNode(Node):
    JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

    def __init__(self) -> None:
        super().__init__('fk_tf_compare_node')

        self.declare_parameter('joint_state_topic', '/arm/joint_states')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('tcp_frame', 'gripper_tcp_link')
        self.declare_parameter('log_period_sec', 0.5)

        # URDF Kinematic Constants [m]
        self.declare_parameter('base_x', 0.095)
        self.declare_parameter('base_y', 0.000)
        self.declare_parameter('z_j2', 0.230)  # 0.080 (deck) + 0.098 (J1) + 0.052 (J2)
        self.declare_parameter('l2', 0.200)
        self.declare_parameter('l3', 0.200)
        self.declare_parameter('l4', 0.100)
        self.declare_parameter('l5', 0.188)    # 0.091 (J6) + 0.097 (TCP)

        joint_state_topic = str(self.get_parameter('joint_state_topic').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.tcp_frame = str(self.get_parameter('tcp_frame').value)
        log_period = float(self.get_parameter('log_period_sec').value)

        self.base_x = float(self.get_parameter('base_x').value)
        self.base_y = float(self.get_parameter('base_y').value)
        self.z_j2 = float(self.get_parameter('z_j2').value)
        self.l2 = float(self.get_parameter('l2').value)
        self.l3 = float(self.get_parameter('l3').value)
        self.l4 = float(self.get_parameter('l4').value)
        self.l5 = float(self.get_parameter('l5').value)

        self.sub = self.create_subscription(
            JointState,
            joint_state_topic,
            self.joint_state_callback,
            10,
        )
        self.fk_pub = self.create_publisher(Point, '/fk_position', 10)
        self.tcp_pose_pub = self.create_publisher(PointStamped, '/arm/tcp_point', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.latest_q: Optional[List[float]] = None
        self.latest_tcp: Optional[np.ndarray] = None
        self.latest_pitch_deg: float = 0.0

        self.create_timer(max(0.1, log_period), self.log_timer_callback)
        self.get_logger().info(
            f'6-DOF FK Monitor started | subscribing to {joint_state_topic}'
        )

    @staticmethod
    def rot_z(q: float) -> np.ndarray:
        c, s = math.cos(q), math.sin(q)
        return np.array([
            [c, -s, 0.0, 0.0],
            [s,  c, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=float)

    @staticmethod
    def rot_y(q: float) -> np.ndarray:
        c, s = math.cos(q), math.sin(q)
        return np.array([
            [ c, 0.0, s, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-s, 0.0, c, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=float)

    @staticmethod
    def trans(x: float, y: float, z: float) -> np.ndarray:
        return np.array([
            [1.0, 0.0, 0.0, x],
            [0.0, 1.0, 0.0, y],
            [0.0, 0.0, 1.0, z],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=float)

    def compute_urdf_fk(self, q: List[float]) -> np.ndarray:
        """Exact 3D Homogeneous transform chain matching `saps_robot.xacro`."""
        q1, q2, q3, q4, q5, q6 = q
        t = self.trans(self.base_x, self.base_y, 0.080)       # arm_base_joint
        t = t @ self.trans(0.0, 0.0, 0.098) @ self.rot_z(q1)  # joint1
        t = t @ self.trans(0.0, 0.072, 0.052) @ self.rot_y(q2)    # joint2
        t = t @ self.trans(0.0, -0.072, self.l2) @ self.rot_y(q3) # joint3
        t = t @ self.trans(0.0, 0.0485, self.l3) @ self.rot_y(q4) # joint4
        t = t @ self.trans(0.0, -0.0485, self.l4) @ self.rot_y(q5)# joint5
        t = t @ self.trans(0.0, 0.0, 0.091) @ self.rot_z(q6)  # joint6
        t = t @ self.trans(0.0, 0.0, 0.097)                   # gripper_tcp_joint
        return t[:3, 3]

    def joint_state_callback(self, msg: JointState) -> None:
        try:
            q = [float(msg.position[msg.name.index(j)]) for j in self.JOINT_NAMES]
        except (ValueError, IndexError):
            return

        self.latest_q = q
        self.latest_tcp = self.compute_urdf_fk(q)

        # Tool pitch relative to horizontal plane (0 deg = forward, -90 deg = straight down)
        phi_from_vertical = q[1] + q[2] + q[3] + q[4]
        self.latest_pitch_deg = 90.0 - math.degrees(phi_from_vertical)

        pt = Point()
        pt.x = float(self.latest_tcp[0])
        pt.y = float(self.latest_tcp[1])
        pt.z = float(self.latest_tcp[2])
        self.fk_pub.publish(pt)

        ps = PointStamped()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.header.frame_id = self.base_frame
        ps.point = pt
        self.tcp_pose_pub.publish(ps)

    def log_timer_callback(self) -> None:
        if self.latest_q is None or self.latest_tcp is None:
            return

        q = self.latest_q
        tcp = self.latest_tcp
        deg_str = ', '.join(f'J{i+1}:{math.degrees(v):+6.1f}°' for i, v in enumerate(q))
        csv_str = ','.join(f'{v:.4f}' for v in q)

        tf_str = ''
        try:
            t = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.tcp_frame,
                rclpy.time.Time(),
            )
            tx = t.transform.translation.x
            ty = t.transform.translation.y
            tz = t.transform.translation.z
            tf_str = f' | [TF2] X:{tx:+.4f}, Y:{ty:+.4f}, Z:{tz:+.4f}'
        except TransformException:
            pass

        self.get_logger().info(
            f'\n  [Angles] {deg_str}\n'
            f'  [Pose CSV (rad)] "{csv_str}"\n'
            f'  [TCP XYZ (m)] X:{tcp[0]:+.4f}, Y:{tcp[1]:+.4f}, Z:{tcp[2]:+.4f} '
            f'(Tool Pitch: {self.latest_pitch_deg:+.1f}°){tf_str}'
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FKMonitorNode()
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
