#!/usr/bin/env python3
"""
[3단계 젯슨 연동] Pico 2 W micro-ROS Wheel Ticks -> Odometry & TF Publisher Node

Subscribes:
  - /wheel_ticks   (std_msgs/msg/Int32MultiArray): [M1(RL), M2(RR), M3(FR), M4(FL)] cumulative ticks
  - /rover/is_auto (std_msgs/msg/Bool): Current manual/auto mode state on Pico 2 W

Publishes:
  - /odom_raw      (nav_msgs/msg/Odometry): 4-wheel Mecanum forward kinematics odometry
  - TF (optional): odom -> base_link (disabled by default when robot_localization EKF is active)
"""

import math
from typing import List, Optional

import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Int32MultiArray
from tf2_ros import TransformBroadcaster


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


class PicoMicroRosOdomNode(Node):
    def __init__(self) -> None:
        super().__init__('pico_microros_odom_node')

        # Rover physical parameters (Measured from Fusion 360 STL: R=40mm, lx=120mm, ly=105.5mm)
        self.declare_parameter('wheel_radius', 0.040)
        self.declare_parameter('lx', 0.120)          # Half wheelbase (m)
        self.declare_parameter('ly', 0.1055)         # Half track width (m)
        self.declare_parameter('ticks_per_rev', 720.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', False)  # False when EKF publishes odom->base_link

        self.wheel_radius: float = float(self.get_parameter('wheel_radius').value)
        self.lx: float = float(self.get_parameter('lx').value)
        self.ly: float = float(self.get_parameter('ly').value)
        self.ticks_per_rev: float = float(self.get_parameter('ticks_per_rev').value)
        self.odom_frame: str = str(self.get_parameter('odom_frame').value)
        self.base_frame: str = str(self.get_parameter('base_frame').value)
        self.publish_tf: bool = bool(self.get_parameter('publish_tf').value)

        self.robot_radius = self.lx + self.ly
        self.meters_per_tick = (2.0 * math.pi * self.wheel_radius) / self.ticks_per_rev

        # Pose state
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.prev_ticks: Optional[List[int]] = None
        self.last_time = self.get_clock().now()
        self.is_auto_mode = False

        self.odom_pub = self.create_publisher(Odometry, 'odom_raw', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.ticks_sub = self.create_subscription(
            Int32MultiArray,
            '/wheel_ticks',
            self.ticks_callback,
            20
        )
        self.mode_sub = self.create_subscription(
            Bool,
            '/rover/is_auto',
            self.mode_callback,
            10
        )

        self.get_logger().info(
            f'Pico micro-ROS Odometry Node started (R={self.wheel_radius}m, '
            f'lx={self.lx}m, ly={self.ly}m, TPR={self.ticks_per_rev})'
        )

    def mode_callback(self, msg: Bool) -> None:
        if msg.data != self.is_auto_mode:
            self.is_auto_mode = msg.data
            mode_str = 'AUTO (/cmd_vel)' if self.is_auto_mode else 'MANUAL (PS2 Controller)'
            self.get_logger().info(f'Rover mode switched to: {mode_str}')

    def ticks_callback(self, msg: Int32MultiArray) -> None:
        if len(msg.data) < 4:
            return

        current_time = self.get_clock().now()
        curr_ticks = [int(msg.data[0]), int(msg.data[1]), int(msg.data[2]), int(msg.data[3])]

        if self.prev_ticks is None:
            self.prev_ticks = curr_ticks
            self.last_time = current_time
            return

        dt = (current_time - self.last_time).nanoseconds / 1e9
        if dt <= 1e-4:
            return

        # Order from Pico: M1(RL), M2(RR), M3(FR), M4(FL)
        d_rl = (curr_ticks[0] - self.prev_ticks[0]) * self.meters_per_tick
        d_rr = (curr_ticks[1] - self.prev_ticks[1]) * self.meters_per_tick
        d_fr = (curr_ticks[2] - self.prev_ticks[2]) * self.meters_per_tick
        d_fl = (curr_ticks[3] - self.prev_ticks[3]) * self.meters_per_tick

        self.prev_ticks = curr_ticks
        self.last_time = current_time

        # 4-wheel Mecanum Forward Kinematics
        dx = (d_fl + d_fr + d_rl + d_rr) / 4.0
        dy = (-d_fl + d_fr + d_rl - d_rr) / 4.0
        dth = (-d_fl + d_fr - d_rl + d_rr) / (4.0 * self.robot_radius)

        vx = dx / dt
        vy = dy / dt
        vw = dth / dt

        # Integrate pose in world frame (midpoint integration)
        mid_th = self.th + 0.5 * dth
        self.x += dx * math.cos(mid_th) - dy * math.sin(mid_th)
        self.y += dx * math.sin(mid_th) + dy * math.cos(mid_th)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))

        q = yaw_to_quaternion(self.th)

        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = q

        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.03

        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = vw
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[7] = 0.01
        odom.twist.covariance[35] = 0.03

        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = 0.0
            t.transform.rotation = q
            self.tf_broadcaster.sendTransform(t)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PicoMicroRosOdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
