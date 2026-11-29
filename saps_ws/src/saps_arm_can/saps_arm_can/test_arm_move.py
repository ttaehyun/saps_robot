#!/usr/bin/env python3
"""
6-DOF Robotic Arm Individual & Simultaneous Motion Test Script (`test_arm_move.py`)

Usage Examples:
  # 1. Move a single joint (e.g., J1 to +15 degrees)
  ros2 run saps_arm_can test_arm_move --joint 1 --deg 15.0

  # 2. Move all 6 joints simultaneously (in degrees)
  ros2 run saps_arm_can test_arm_move --all 15.0 -10.0 20.0 0.0 10.0 30.0

  # 3. Save current pose as Custom Home (or Drop) and move to it anytime
  ros2 run saps_arm_can test_arm_move --save-home
  ros2 run saps_arm_can test_arm_move --home
  ros2 run saps_arm_can test_arm_move --save-drop
  ros2 run saps_arm_can test_arm_move --drop

  # 4. Return all 6 joints to 0 deg (Vertical Zero Origin)
  ros2 run saps_arm_can test_arm_move --zero

  # 5. Call utility services (/arm/set_zero, /arm/disable, /arm/estop)
  ros2 run saps_arm_can test_arm_move --set-zero
  ros2 run saps_arm_can test_arm_move --disable
  ros2 run saps_arm_can test_arm_move --estop
"""

import argparse
import json
import math
import os
import sys
import time
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


class ArmMoveTester(Node):
    JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
    CUSTOM_POSES_FILE = '/home/a/saps_robot/saps_ws/src/saps_arm_can/config/saps_arm_custom_poses.json'

    def __init__(self) -> None:
        super().__init__('test_arm_move_node')
        self.cmd_pub = self.create_publisher(JointState, '/arm/joint_commands', 10)
        self.state_sub = self.create_subscription(
            JointState,
            '/arm/joint_states',
            self._state_cb,
            10
        )
        self.latest_state: Optional[JointState] = None

    def _state_cb(self, msg: JointState) -> None:
        self.latest_state = msg

    def wait_for_joint_states(self, timeout_sec: float = 2.0) -> Optional[JointState]:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and self.latest_state is None:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.latest_state

    def wait_for_subscribers(self, timeout_sec: float = 2.0) -> bool:
        start_t = time.monotonic()
        while time.monotonic() - start_t < timeout_sec:
            if self.cmd_pub.get_subscription_count() > 0:
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return False

    def publish_command(
        self,
        names: List[str],
        positions_rad: List[float],
        velocities_rad_s: Optional[List[float]] = None,
        efforts: Optional[List[float]] = None,
        use_smooth_quintic: bool = True,
        base_move_time: float = 2.5,
        max_joint_vel_deg_s: float = 25.0,
        rate_hz: float = 30.0
    ) -> None:
        # 1. Wait for subscriber discovery
        if not self.wait_for_subscribers(timeout_sec=2.0):
            self.get_logger().warn('No subscriber found on /arm/joint_commands! Is mks_can_bridge_node running?')

        # 2. Check current state for comparison & build start vector q_start
        self.wait_for_joint_states(timeout_sec=1.0)
        q_start: List[float] = []
        max_delta_rad = 0.0

        if self.latest_state is not None:
            for n, target_rad in zip(names, positions_rad):
                if n in self.latest_state.name:
                    idx = self.latest_state.name.index(n)
                    curr_rad = float(self.latest_state.position[idx])
                    q_start.append(curr_rad)
                    curr_deg = math.degrees(curr_rad)
                    target_deg = math.degrees(target_rad)
                    delta_rad = abs(target_rad - curr_rad)
                    max_delta_rad = max(max_delta_rad, delta_rad)
                    if abs(curr_deg - target_deg) < 0.2:
                        self.get_logger().info(
                            f'ℹ️ [{n}] Already at target position: {curr_deg:.2f}° (diff < 0.2°).'
                        )
                    else:
                        self.get_logger().info(
                            f'🚀 [{n}] Moving from {curr_deg:.2f}° to target {target_deg:.2f}° (Δ {target_deg - curr_deg:+.2f}°)'
                        )
                else:
                    q_start.append(target_rad)

        # 3. Time-Synchronized 30Hz Quintic Minimum-Jerk Trajectory Streaming (same as ik_controller_dh.py)
        if (
            use_smooth_quintic
            and len(q_start) == len(positions_rad)
            and max_delta_rad >= math.radians(0.2)
            and velocities_rad_s is None
        ):
            max_vel_rad_s = math.radians(max(5.0, max_joint_vel_deg_s))
            min_required_time = (1.875 * max_delta_rad) / max_vel_rad_s
            duration = max(0.8, base_move_time, min_required_time)
            steps = max(2, int(round(duration * rate_hz)))
            dt = duration / steps

            deg_str = ', '.join(f'{n}={math.degrees(p):.2f}°' for n, p in zip(names, positions_rad))
            self.get_logger().info(
                f'🌊 Streaming 30Hz Time-Synchronized Quintic Trajectory -> [{deg_str}] '
                f'(duration={duration:.2f}s, max_vel={max_joint_vel_deg_s:.1f}°/s)'
            )

            last_log_t = 0.0
            for step in range(1, steps + 1):
                tau = step / steps
                # Quintic Minimum-Jerk position & velocity profiles
                s = 10.0 * (tau ** 3) - 15.0 * (tau ** 4) + 6.0 * (tau ** 5)
                ds_dt = (30.0 * (tau ** 2) - 60.0 * (tau ** 3) + 30.0 * (tau ** 4)) / duration

                q_cmd = [q0 + (qf - q0) * s for q0, qf in zip(q_start, positions_rad)]
                # Provide 1.2x headroom on dynamic speed limit so MKS closed-loop tracks smoothly
                v_cmd = [
                    max(0.05, abs(qf - q0) * ds_dt * 1.2)
                    for q0, qf in zip(q_start, positions_rad)
                ]

                msg = JointState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = names
                msg.position = q_cmd
                msg.velocity = v_cmd
                if efforts:
                    msg.effort = efforts
                self.cmd_pub.publish(msg)

                rclpy.spin_once(self, timeout_sec=0.002)
                if self.latest_state is not None and (time.monotonic() - last_log_t > 0.4):
                    last_log_t = time.monotonic()
                    status_parts = [
                        f'{n}: {math.degrees(self.latest_state.position[self.latest_state.name.index(n)]):+6.2f}°'
                        for n in names if n in self.latest_state.name
                    ]
                    self.get_logger().info(f'   ... [{int(tau * 100):3d}%] {", ".join(status_parts)}')

                time.sleep(dt)

            # Final zero-velocity hold packet at exact target
            final_msg = JointState()
            final_msg.header.stamp = self.get_clock().now().to_msg()
            final_msg.name = names
            final_msg.position = positions_rad
            self.cmd_pub.publish(final_msg)
        else:
            # Direct single-step command (used when explicit --speed RPM is requested or diff < 0.2 deg)
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = names
            msg.position = positions_rad
            if velocities_rad_s:
                msg.velocity = velocities_rad_s
            if efforts:
                msg.effort = efforts

            for _ in range(3):
                self.cmd_pub.publish(msg)
                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(0.02)

            deg_str = ', '.join(f'{n}={math.degrees(p):.2f}°' for n, p in zip(names, positions_rad))
            self.get_logger().info(f'Command delivered -> [{deg_str}]')

        # 4. Monitor final settling (up to 1.5s after trajectory completion)
        start_wait = time.monotonic()
        arrived = False
        while time.monotonic() - start_wait < 1.5:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.latest_state is None:
                continue

            max_err_deg = 0.0
            for n, target_rad in zip(names, positions_rad):
                if n in self.latest_state.name:
                    idx = self.latest_state.name.index(n)
                    p_deg = math.degrees(self.latest_state.position[idx])
                    t_deg = math.degrees(target_rad)
                    max_err_deg = max(max_err_deg, abs(t_deg - p_deg))

            if max_err_deg < 0.4:
                arrived = True
                break

        # Final report
        if self.latest_state is not None:
            summary = ', '.join(
                f'{n}: {math.degrees(p):+6.2f}°'
                for n, p in zip(self.latest_state.name, self.latest_state.position)
                if n in names
            )
            if arrived:
                self.get_logger().info(f'✅ Motion complete! Target reached -> [{summary}]')
            else:
                self.get_logger().info(f'🏁 Motion settled -> [{summary}]')

    def call_trigger_service(self, srv_name: str) -> bool:
        client = self.create_client(Trigger, srv_name)
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error(f'Service "{srv_name}" not available! Is mks_can_bridge_node running?')
            return False
        req = Trigger.Request()
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        if future.result() is not None:
            res = future.result()
            self.get_logger().info(f'Service "{srv_name}" response: success={res.success} | "{res.message}"')
            return res.success
        self.get_logger().error(f'Service "{srv_name}" call timed out.')
        return False

    def load_custom_poses(self) -> Dict[str, dict]:
        if not os.path.exists(self.CUSTOM_POSES_FILE):
            return {}
        try:
            with open(self.CUSTOM_POSES_FILE, 'r', encoding='utf-8') as f:
                return json.load(f)
        except Exception as exc:
            self.get_logger().warn(f'Failed to read {self.CUSTOM_POSES_FILE}: {exc}')
            return {}

    def save_current_as_named_pose(self, pose_name: str) -> bool:
        state = self.wait_for_joint_states(timeout_sec=2.0)
        if state is None:
            self.get_logger().error('No /arm/joint_states received! Is mks_can_bridge_node running?')
            return False

        positions_rad = []
        for j_name in self.JOINT_NAMES:
            if j_name not in state.name:
                self.get_logger().error(f'Joint {j_name} missing from /arm/joint_states')
                return False
            idx = state.name.index(j_name)
            positions_rad.append(round(float(state.position[idx]), 6))

        positions_deg = [round(math.degrees(r), 2) for r in positions_rad]
        poses = self.load_custom_poses()
        poses[pose_name] = {
            'timestamp': time.time(),
            'joint_names': self.JOINT_NAMES,
            'positions_rad': positions_rad,
            'positions_deg': positions_deg,
            'pose_csv_rad': ','.join(f'{r:.4f}' for r in positions_rad),
        }

        os.makedirs(os.path.dirname(self.CUSTOM_POSES_FILE), exist_ok=True)
        with open(self.CUSTOM_POSES_FILE, 'w', encoding='utf-8') as f:
            json.dump(poses, f, indent=2)

        deg_str = ', '.join(f'{n}={d:+.2f}°' for n, d in zip(self.JOINT_NAMES, positions_deg))
        self.get_logger().info(
            f'💾 Saved current pose as "{pose_name}" in {self.CUSTOM_POSES_FILE}\n'
            f'   -> [{deg_str}]'
        )
        return True

    def get_named_pose_rad(self, pose_name: str, fallback_rad: List[float]) -> List[float]:
        poses = self.load_custom_poses()
        entry = poses.get(pose_name)
        if entry and len(entry.get('positions_rad', [])) == 6:
            rads = [float(x) for x in entry['positions_rad']]
            deg_str = ', '.join(f'J{i+1}={math.degrees(r):+.1f}°' for i, r in enumerate(rads))
            self.get_logger().info(f'📂 Loaded custom "{pose_name}" pose from file -> [{deg_str}]')
            return rads
        self.get_logger().info(f'ℹ️ No custom "{pose_name}" saved yet; using default pose.')
        return fallback_rad


def main() -> None:
    parser = argparse.ArgumentParser(description='6-DOF MKS CAN Arm Motion Tester')
    parser.add_argument('--joint', type=int, choices=[1, 2, 3, 4, 5, 6], help='Single joint index (1~6)')
    parser.add_argument('--deg', type=float, help='Target angle in degrees for --joint')
    parser.add_argument('--speed', type=int, default=None, help='Motor speed in RPM (e.g. 100, 200, 300)')
    parser.add_argument('--acc', type=int, default=None, help='Acceleration 0~255 (e.g. 100, 150)')
    parser.add_argument('--max-vel', type=float, default=25.0, help='Max joint angular velocity in deg/s for smooth quintic trajectory (default: 25.0)')
    parser.add_argument('--move-time', type=float, default=2.5, help='Minimum move time in seconds for smooth quintic trajectory (default: 2.5)')
    parser.add_argument('--all', type=float, nargs=6, metavar=('J1', 'J2', 'J3', 'J4', 'J5', 'J6'),
                        help='Target angles in degrees for all 6 joints simultaneously')
    parser.add_argument('--home', action='store_true', help='Move to saved Custom Home pose (or 0 deg if not saved)')
    parser.add_argument('--save-home', action='store_true', help='Save current arm posture as Custom Home pose')
    parser.add_argument('--drop', action='store_true', help='Move to saved Custom Drop (collection bin) pose')
    parser.add_argument('--save-drop', action='store_true', help='Save current arm posture as Custom Drop pose')
    parser.add_argument('--zero', action='store_true', help='Move all 6 joints to 0.0 deg (vertical straight up)')
    parser.add_argument('--status', action='store_true', help='Print current /arm/joint_states')
    parser.add_argument('--set-zero', action='store_true', help='Call /arm/set_zero service')
    parser.add_argument('--enable', action='store_true', help='Call /arm/enable service (lock motor torque)')
    parser.add_argument('--disable', action='store_true', help='Call /arm/disable service (release motor torque)')
    parser.add_argument('--estop', action='store_true', help='Call /arm/estop service')

    # Filter out ROS 2 internal arguments if any
    clean_argv = [a for a in sys.argv[1:] if not a.startswith('--ros-args')]
    args = parser.parse_args(clean_argv)

    rclpy.init()
    tester = ArmMoveTester()

    # Pre-calculate velocity/effort override if requested
    gear_table = [20.0, 30.0, 30.0, 20.0, 20.0, 1.0]

    try:
        if args.estop:
            tester.call_trigger_service('/arm/estop')
        elif args.enable:
            tester.call_trigger_service('/arm/enable')
        elif args.disable:
            tester.call_trigger_service('/arm/disable')
        elif args.set_zero:
            tester.call_trigger_service('/arm/set_zero')
        elif args.save_home:
            tester.save_current_as_named_pose('home')
        elif args.save_drop:
            tester.save_current_as_named_pose('drop')
        elif args.home:
            target_rads = tester.get_named_pose_rad('home', [0.0] * 6)
            tester.publish_command(
                tester.JOINT_NAMES,
                target_rads,
                base_move_time=args.move_time,
                max_joint_vel_deg_s=args.max_vel,
            )
        elif args.drop:
            target_rads = tester.get_named_pose_rad('drop', [0.0, -0.35, 0.70, 0.80, 0.40, 0.0])
            tester.publish_command(
                tester.JOINT_NAMES,
                target_rads,
                base_move_time=args.move_time,
                max_joint_vel_deg_s=args.max_vel,
            )
        elif args.zero:
            tester.publish_command(
                tester.JOINT_NAMES,
                [0.0] * 6,
                base_move_time=args.move_time,
                max_joint_vel_deg_s=args.max_vel,
            )
        elif args.all is not None:
            rads = [math.radians(d) for d in args.all]
            tester.publish_command(
                tester.JOINT_NAMES,
                rads,
                base_move_time=args.move_time,
                max_joint_vel_deg_s=args.max_vel,
            )
        elif args.joint is not None and args.deg is not None:
            j_name = f'joint{args.joint}'
            vels = None
            efforts = None
            gear = gear_table[args.joint - 1]
            if args.speed is not None:
                joint_rad_s = (args.speed * 2.0 * math.pi) / (60.0 * gear)
                vels = [joint_rad_s]
            if args.acc is not None:
                efforts = [float(args.acc)]
            tester.publish_command(
                [j_name],
                [math.radians(args.deg)],
                velocities_rad_s=vels,
                efforts=efforts,
                base_move_time=args.move_time,
                max_joint_vel_deg_s=args.max_vel,
            )
        else:
            # Default: print current joint state
            state = tester.wait_for_joint_states(timeout_sec=2.0)
            if state is None:
                tester.get_logger().warn('No /arm/joint_states received within 2.0s.')
            else:
                summary = ', '.join(
                    f'{n}: {math.degrees(p):+7.2f}° ({p:+.4f} rad)'
                    for n, p in zip(state.name, state.position)
                )
                tester.get_logger().info(f'Current Arm Joint States -> {summary}')
    finally:
        tester.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
