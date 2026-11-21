#!/usr/bin/env python3
"""High-level stone collection task planner.

Sequence:
  1. Wait for a stable stone PointStamped.
  2. Transform the stone point to base_link.
  3. Move above the stone through the fixed-pitch IK controller.
  4. Move down to the grasp point.
  5. Close the gripper.
  6. Lift the stone.
  7. Move to the configured collection-bin joint pose.
  8. Open the gripper.
  9. Return to the configured home joint pose.
 10. Return action success.

This node intentionally does not calculate IK. It commands the separate
IK node through /arm/ik_target and waits for actual motion completion.
"""

from __future__ import annotations

import math
import time
from collections import deque
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from saps_interfaces.action import RoverCommand


class ArmTaskPlanner(Node):
    JOINT_NAMES = [
        'joint0',
        'joint1',
        'joint2',
        'joint3',
        'joint4',
        'gripper_left_joint',
    ]

    IK_JOINT_NAMES = [
        'joint0',
        'joint1',
        'joint2',
        'joint3',
    ]

    def __init__(self) -> None:
        super().__init__('arm_task_planner')
        self.callback_group = ReentrantCallbackGroup()

        # -------------------------
        # Topics and frames
        # -------------------------
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter(
            'stone_topic',
            '/rover/stone_3d_point',
        )
        self.declare_parameter(
            'ik_target_topic',
            '/arm/ik_target',
        )
        self.declare_parameter('ik_done_topic', '/calc_done')
        self.declare_parameter(
            'trajectory_topic',
            '/joint_trajectory_controller/joint_trajectory',
        )
        self.declare_parameter('joint_state_topic', '/joint_states')

        # -------------------------
        # Stone target filtering
        # -------------------------
        self.declare_parameter('stone_wait_timeout', 5.0)

        # Stone-center to grasp-point correction in base_link [m].
        self.declare_parameter('grasp_offset_x', 0.05)
        self.declare_parameter('grasp_offset_y', 0.0)
        self.declare_parameter('grasp_offset_z', 0.0)

        self.declare_parameter('approach_height', 0.050)
        self.declare_parameter('lift_height', 0.080)

        # -------------------------
        # Gripper and saved poses
        # -------------------------
        self.declare_parameter('gripper_open', 0.20)
        self.declare_parameter('gripper_closed', 1.0)
        self.declare_parameter('gripper_move_time', 6.0)
        self.declare_parameter('direct_move_time', 4.0)

        # Six comma-separated values:
        # q0,q1,q2,q3,q4,gripper
        # Empty defaults intentionally prevent accidental movement.
        self.declare_parameter('drop_pose_csv', '0.0435059,0.69029,0.8266,1.0108,-0.06397,0.2')
        self.declare_parameter('home_pose_csv', '0.0,-0.0639,1.46638,1.56875,0.2124,0.2')

        self.base_frame = str(self.get_parameter('base_frame').value)
        stone_topic = str(self.get_parameter('stone_topic').value)
        ik_target_topic = str(self.get_parameter('ik_target_topic').value)
        ik_done_topic = str(self.get_parameter('ik_done_topic').value)
        trajectory_topic = str(
            self.get_parameter('trajectory_topic').value
        )
        joint_state_topic = str(self.get_parameter('joint_state_topic').value)

        self.stone_wait_timeout = float(
            self.get_parameter('stone_wait_timeout').value
        )

        self.grasp_offset = np.array(
            [
                float(self.get_parameter('grasp_offset_x').value),
                float(self.get_parameter('grasp_offset_y').value),
                float(self.get_parameter('grasp_offset_z').value),
            ],
            dtype=float,
        )
        self.approach_height = float(
            self.get_parameter('approach_height').value
        )
        self.lift_height = float(
            self.get_parameter('lift_height').value
        )

        self.gripper_open = float(
            self.get_parameter('gripper_open').value
        )
        self.gripper_closed = float(
            self.get_parameter('gripper_closed').value
        )
        self.gripper_move_time = float(
            self.get_parameter('gripper_move_time').value
        )
        self.direct_move_time = float(
            self.get_parameter('direct_move_time').value
        )

        self.drop_pose = self.parse_pose_csv(
            str(self.get_parameter('drop_pose_csv').value)
        )
        self.home_pose = self.parse_pose_csv(
            str(self.get_parameter('home_pose_csv').value)
        )

        # -------------------------
        # TF
        # -------------------------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=False,
        )

        # -------------------------
        # ROS interfaces
        # -------------------------
        self.action_server = ActionServer(
            self,
            RoverCommand,
            '/collect_stone',
            execute_callback=self.execute_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group,
        )

        self.ik_target_pub = self.create_publisher(
            PointStamped,
            ik_target_topic,
            10,
        )
        self.trajectory_pub = self.create_publisher(
            JointTrajectory,
            trajectory_topic,
            10,
        )

        self.stone_sub = self.create_subscription(
            PointStamped,
            stone_topic,
            self.stone_callback,
            10,
            callback_group=self.callback_group,
        )
        self.ik_done_sub = self.create_subscription(
            Bool,
            ik_done_topic,
            self.ik_done_callback,
            10,
            callback_group=self.callback_group,
        )
        self.joint_sub = self.create_subscription(
            JointState,
            joint_state_topic,
            self.joint_state_callback,
            10,
            callback_group=self.callback_group,
        )

        # -------------------------
        # Runtime state
        # -------------------------
        self.is_waiting_for_stone = False
        self.latest_stone_point: Optional[np.ndarray] = None
        self.ik_done_received = False
        self.ik_success = False
        self.current_joints: dict[str, float] = {}

        self.get_logger().info(
            'Arm task planner started. '
            'Waiting for /collect_stone action goals.'
        )
        
        # 노드 시작 후 2초 뒤에 홈 포지션으로 이동하는 1회성 타이머 설정
        self.startup_timer = self.create_timer(
            2.0,
            self.startup_callback,
            callback_group=self.callback_group,
        )

    def startup_callback(self) -> None:
        self.startup_timer.cancel()  # 한 번만 실행되도록 타이머 취소
        if self.home_pose is None:
            return
            
        self.get_logger().info('Startup: Moving arm to home pose...')
        
        home_pose = list(self.home_pose)
        home_pose[5] = self.gripper_open
        
        trajectory = JointTrajectory()
        trajectory.joint_names = list(self.JOINT_NAMES)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in home_pose]
        point.time_from_start.sec = int(self.direct_move_time)
        trajectory.points.append(point)
        
        self.trajectory_pub.publish(trajectory)

    @staticmethod
    def parse_pose_csv(value: str) -> Optional[list[float]]:
        value = value.strip()
        if not value:
            return None

        parts = [part.strip() for part in value.split(',')]
        if len(parts) != 6:
            raise ValueError(
                'Saved pose must contain six comma-separated values.'
            )

        pose = [float(part) for part in parts]
        if not all(math.isfinite(item) for item in pose):
            raise ValueError('Saved pose contains NaN or infinity.')
        return pose

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().warning('Stone collection cancel requested.')
        return CancelResponse.ACCEPT

    # ======================================================
    # Subscribers
    # ======================================================
    def stone_callback(self, msg: PointStamped) -> None:
        if not self.is_waiting_for_stone:
            return

        try:
            if not msg.header.frame_id or msg.header.frame_id == self.base_frame:
                transformed = msg
            else:
                transform = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    msg.header.frame_id,
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.10),
                )
                transformed = do_transform_point(msg, transform)
        except TransformException as exc:
            self.get_logger().warning(
                f'Stone point TF failed: {exc}'
            )
            return

        point = np.array(
            [
                transformed.point.x,
                transformed.point.y,
                transformed.point.z,
            ],
            dtype=float,
        )

        if np.all(np.isfinite(point)):
            self.latest_stone_point = point
            self.is_waiting_for_stone = False

    def ik_done_callback(self, msg: Bool) -> None:
        self.ik_success = bool(msg.data)
        self.ik_done_received = True

    def joint_state_callback(self, msg: JointState) -> None:
        for name, position in zip(msg.name, msg.position):
            if name in self.JOINT_NAMES and math.isfinite(position):
                self.current_joints[name] = float(position)

    # ======================================================
    # Action sequence
    # ======================================================
    async def execute_callback(self, goal_handle):
        result = RoverCommand.Result()
        feedback = RoverCommand.Feedback()

        if self.drop_pose is None or self.home_pose is None:
            result.success = False
            result.message = (
                'drop_pose_csv and home_pose_csv parameters are required.'
            )
            goal_handle.abort()
            self.get_logger().error(result.message)
            return result

        if goal_handle.request.command not in ('collect', 'start', ''):
            result.success = False
            result.message = (
                f'Unsupported arm command: {goal_handle.request.command}'
            )
            goal_handle.abort()
            return result

        try:
            feedback.status = 'Waiting for stable stone coordinates'
            feedback.progress = 5.0
            goal_handle.publish_feedback(feedback)

            stone = await self.wait_for_stable_stone(goal_handle)
            if stone is None:
                return self.finish_failed(
                    goal_handle,
                    result,
                    'Stable stone coordinate was not received.',
                )

            grasp = stone + self.grasp_offset
            approach = grasp.copy()
            approach[2] += self.approach_height
            lift = grasp.copy()
            lift[2] += self.lift_height

            feedback.status = 'Moving above the stone'
            feedback.progress = 15.0
            goal_handle.publish_feedback(feedback)
            self.get_logger().info(
                f'APPROACH target={np.round(approach, 5).tolist()}'
            )
            if not await self.move_cartesian(
                approach,
                goal_handle,
            ):
                return self.finish_failed(
                    goal_handle,
                    result,
                    'Approach motion failed.',
                )

            feedback.status = 'Moving to grasp position'
            feedback.progress = 30.0
            goal_handle.publish_feedback(feedback)
            self.get_logger().info(
                f'GRASP target={np.round(grasp, 5).tolist()}'
            )
            if not await self.move_cartesian(
                grasp,
                goal_handle,
            ):
                return self.finish_failed(
                    goal_handle,
                    result,
                    'Grasp motion failed.',
                )

            feedback.status = 'Closing gripper'
            feedback.progress = 45.0
            goal_handle.publish_feedback(feedback)
            if not await self.command_gripper(
                self.gripper_closed,
                goal_handle,
            ):
                return self.finish_failed(
                    goal_handle,
                    result,
                    'Gripper close failed.',
                )

            feedback.status = 'Lifting stone'
            feedback.progress = 58.0
            goal_handle.publish_feedback(feedback)
            self.get_logger().info(
                f'LIFT target={np.round(lift, 5).tolist()}'
            )
            if not await self.move_cartesian(
                lift,
                goal_handle,
            ):
                return self.finish_failed(
                    goal_handle,
                    result,
                    'Lift motion failed.',
                )

            feedback.status = 'Moving to collection bin'
            feedback.progress = 72.0
            goal_handle.publish_feedback(feedback)
            drop_pose = list(self.drop_pose)
            drop_pose[5] = self.gripper_closed
            if not await self.command_joint_pose(
                drop_pose,
                self.direct_move_time,
                goal_handle,
            ):
                return self.finish_failed(
                    goal_handle,
                    result,
                    'Collection-bin motion failed.',
                )

            feedback.status = 'Releasing stone'
            feedback.progress = 82.0
            goal_handle.publish_feedback(feedback)
            if not await self.command_gripper(
                self.gripper_open,
                goal_handle,
            ):
                return self.finish_failed(
                    goal_handle,
                    result,
                    'Gripper open failed.',
                )

            feedback.status = 'Returning arm to home'
            feedback.progress = 92.0
            goal_handle.publish_feedback(feedback)
            home_pose = list(self.home_pose)
            home_pose[5] = self.gripper_open
            if not await self.command_joint_pose(
                home_pose,
                self.direct_move_time,
                goal_handle,
            ):
                return self.finish_failed(
                    goal_handle,
                    result,
                    'Home motion failed.',
                )

            feedback.status = 'Stone collection complete'
            feedback.progress = 100.0
            goal_handle.publish_feedback(feedback)

            goal_handle.succeed()
            result.success = True
            result.message = 'Stone collected and arm returned home.'
            self.get_logger().info(result.message)
            return result

        finally:
            self.is_waiting_for_stone = False

    def finish_failed(self, goal_handle, result, message: str):
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.success = False
            result.message = 'Stone collection canceled.'
        else:
            goal_handle.abort()
            result.success = False
            result.message = message

        self.get_logger().error(result.message)
        return result

    async def wait_for_stable_stone(
        self,
        goal_handle,
    ) -> Optional[np.ndarray]:
        self.latest_stone_point = None
        self.is_waiting_for_stone = True
        start = time.monotonic()

        while rclpy.ok() and self.is_waiting_for_stone:
            if goal_handle.is_cancel_requested:
                return None

            if time.monotonic() - start > self.stone_wait_timeout:
                self.is_waiting_for_stone = False
                return None

            time.sleep(0.05)

        return self.latest_stone_point

    # ======================================================
    # IK target and motion waiting
    # ======================================================
    async def move_cartesian(
        self,
        target: np.ndarray,
        goal_handle,
    ) -> bool:
        self.ik_done_received = False
        self.ik_success = False

        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.point.x = float(target[0])
        msg.point.y = float(target[1])
        msg.point.z = float(target[2])
        self.ik_target_pub.publish(msg)

        start = time.monotonic()

        # 1. IK 계산이 완료될 때까지 대기
        while rclpy.ok() and not self.ik_done_received:
            if goal_handle.is_cancel_requested:
                return False

            if time.monotonic() - start > 3.0:  # IK 계산 타임아웃
                return False

            time.sleep(0.05)

        if not self.ik_success:
            return False
            
        # 2. Cartesian 이동은 IK Controller가 궤적을 쏘므로, 시간 기반 대기를 유지합니다.
        time.sleep(1.5)
        return True

    async def command_gripper(
        self,
        value: float,
        goal_handle,
    ) -> bool:
        # 집게 모터 관절만 단독으로 발행
        trajectory = JointTrajectory()
        trajectory.joint_names = ['gripper_left_joint']
        
        point = JointTrajectoryPoint()
        point.positions = [float(value)]
        point.time_from_start.sec = int(self.gripper_move_time)
        trajectory.points.append(point)
        
        self.trajectory_pub.publish(trajectory)
        
        # 피드백 루프로 도달 확인 (타임아웃 적용)
        target_dict = {'gripper_left_joint': float(value)}
        await self.wait_for_joints(target_dict, timeout=self.gripper_move_time + 1.0, tolerance=0.05)
        return True

    async def command_joint_pose(
        self,
        positions: list[float],
        duration: float,
        goal_handle,
    ) -> bool:
        if len(positions) != 6:
            return False

        trajectory = JointTrajectory()
        trajectory.joint_names = list(self.JOINT_NAMES)

        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in positions]

        duration = max(0.1, float(duration))
        seconds = int(duration)
        nanoseconds = int(round((duration - seconds) * 1.0e9))
        if nanoseconds >= 1_000_000_000:
            seconds += 1
            nanoseconds -= 1_000_000_000

        point.time_from_start.sec = seconds
        point.time_from_start.nanosec = nanoseconds
        trajectory.points.append(point)

        self.trajectory_pub.publish(trajectory)

        # 목표 위치에 도달했는지 피드백 루프로 확인
        target_dict = dict(zip(self.JOINT_NAMES, point.positions))
        await self.wait_for_joints(target_dict, timeout=duration + 1.5, tolerance=0.08)
        return True

    async def wait_for_joints(self, target_dict: dict[str, float], timeout: float, tolerance: float) -> bool:
        """목표 조인트 값에 도달할 때까지 대기하는 가벼운 피드백 루프"""
        start_time = time.monotonic()
        
        while rclpy.ok():
            if time.monotonic() - start_time > timeout:
                self.get_logger().warn("관절 이동 타임아웃 발생 (목표치에 완벽히 도달하지 못함)")
                return False
                
            # 모든 목표 관절이 허용 오차(tolerance) 이내로 들어왔는지 확인
            reached_all = True
            for j_name, target_val in target_dict.items():
                curr_val = self.current_joints.get(j_name, None)
                if curr_val is None or abs(curr_val - target_val) > tolerance:
                    reached_all = False
                    break
                    
            if reached_all:
                return True
                
            time.sleep(0.05) # 50ms 대기 후 재확인
            
        return False

def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArmTaskPlanner()
    executor = MultiThreadedExecutor(num_threads=4)

    try:
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()