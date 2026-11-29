#!/usr/bin/env python3
"""
Test Mock Stone & ToF Publisher (`test_moving_stone.py`)

Simulates a moving stone and Eye-in-Hand VL53L8CX 8x8 point cloud for testing:
  1. Initially publishes stone at (0.35, 0.00, 0.06) m.
  2. Automatically detects when the arm starts moving toward the stone (by listening to `/arm/ik_target`),
     then 1.2 seconds later shifts the stone to (0.35, +0.12, 0.06) m in mid-flight to trigger C2 replanning!
  3. Simulates an elongated stone oriented at +35° in world frame, properly accounting for current `joint6`
     rotation in `tof_link`.
"""

import math
import struct
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState, PointCloud2, PointField
from std_msgs.msg import Header


class MockMovingStoneNode(Node):
    def __init__(self):
        super().__init__('mock_moving_stone')

        self.stone_pub = self.create_publisher(PointStamped, '/rover/stone_3d_point', 10)
        self.tof_pub = self.create_publisher(PointCloud2, '/vl53l8cx/points', 10)

        self.ik_target_sub = self.create_subscription(
            PointStamped,
            '/arm/ik_target',
            self.ik_target_callback,
            10,
        )
        self.joint_state_sub = self.create_subscription(
            JointState,
            '/arm/joint_states',
            self.joint_state_callback,
            10,
        )

        self.motion_start_time = None
        self.replan_triggered = False
        self.current_j6_rad = 0.0
        self.stone_world_angle_deg = 35.0

        # Publish at 10Hz
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info('Mock Moving Stone Node Ready!')
        self.get_logger().info('  - Waiting for /collect_stone action to start arm motion...')
        self.get_logger().info('  - 1.2s after arm starts approaching (0.35, 0.00, 0.06), stone will move to (0.35, +0.12, 0.06)!')

    def joint_state_callback(self, msg: JointState):
        if 'joint6' in msg.name:
            idx = msg.name.index('joint6')
            if idx < len(msg.position):
                self.current_j6_rad = float(msg.position[idx])

    def ik_target_callback(self, msg: PointStamped):
        # Detect initial approach motion toward (0.35, 0.00, 0.12)
        if self.motion_start_time is None and abs(msg.point.y) < 0.02:
            self.motion_start_time = time.monotonic()
            self.replan_triggered = False
            self.get_logger().info('[ARM STARTED MOVING] Will shift stone in 1.2 seconds...')

    def timer_callback(self):
        now = time.monotonic()

        # 1. Determine Stone Position
        if self.motion_start_time is not None and (now - self.motion_start_time) >= 1.2:
            if not self.replan_triggered:
                self.get_logger().info('>>> [EVENT] Stone MOVED to Y = +0.12m in mid-flight! (Triggering C2 Replan) <<<')
                self.replan_triggered = True
            x, y, z = 0.35, 0.12, 0.06
        else:
            x, y, z = 0.35, 0.00, 0.06

        stone_msg = PointStamped()
        stone_msg.header.stamp = self.get_clock().now().to_msg()
        stone_msg.header.frame_id = 'base_link'
        stone_msg.point.x = x
        stone_msg.point.y = y
        stone_msg.point.z = z
        self.stone_pub.publish(stone_msg)

        # 2. Publish Simulated 8x8 ToF Point Cloud (accounting for current J6 angle)
        relative_angle_deg = self.stone_world_angle_deg - math.degrees(self.current_j6_rad)
        tof_msg = self.generate_simulated_tof_cloud(theta_deg=relative_angle_deg)
        self.tof_pub.publish(tof_msg)

    def generate_simulated_tof_cloud(self, theta_deg: float) -> PointCloud2:
        """Create an 8x8 point cloud in tof_link with an elongated rock rotated at theta_deg."""
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'tof_link'

        rad = math.radians(theta_deg)
        cos_t, sin_t = math.cos(rad), math.sin(rad)

        pts = []
        for r in range(8):
            for c in range(8):
                lx = (c - 3.5) * 0.006
                ly = (r - 3.5) * 0.006

                rx = lx * cos_t + ly * sin_t
                ry = -lx * sin_t + ly * cos_t

                is_rock = (rx / 0.015) ** 2 + (ry / 0.006) ** 2 <= 1.0
                lz = 0.075 if is_rock else 0.100
                pts.append((lx, ly, lz))

        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        data = bytearray()
        for p in pts:
            data.extend(struct.pack('<fff', p[0], p[1], p[2]))

        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = len(pts)
        msg.fields = fields
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(pts)
        msg.data = bytes(data)
        msg.is_dense = True
        return msg


def main():
    rclpy.init()
    node = MockMovingStoneNode()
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
