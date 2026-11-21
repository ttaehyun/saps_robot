#!/usr/bin/env python3
"""Mission director: Nav2 -> stone alignment -> arm collection -> result."""

from __future__ import annotations

import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from saps_interfaces.action import RoverCommand


class LocalTaskPlanner(Node):
    def __init__(self) -> None:
        super().__init__('local_task_planner')
        self.callback_group = ReentrantCallbackGroup()

        self.action_server = ActionServer(
            self,
            RoverCommand,
            '/rover_command',
            execute_callback=self.execute_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group,
        )

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose',
            callback_group=self.callback_group,
        )
        self.align_client = ActionClient(
            self,
            RoverCommand,
            '/align_stone',
            callback_group=self.callback_group,
        )
        self.collect_client = ActionClient(
            self,
            RoverCommand,
            '/collect_stone',
            callback_group=self.callback_group,
        )

        self.get_logger().info(
            'Mission director started: Nav2 -> Align -> Collect.'
        )

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().warning('Mission cancellation requested.')
        return CancelResponse.ACCEPT

    async def execute_callback(self, goal_handle):
        command = goal_handle.request.command
        result = RoverCommand.Result()
        feedback = RoverCommand.Feedback()

        if command == 'start':
            status, message = await self.execute_collect_sequence(
                goal_handle,
                feedback,
            )
        elif command == 'return':
            status, message = await self.execute_return_sequence(
                goal_handle,
                feedback,
            )
        else:
            status = 'FAILED'
            message = f'Unknown task command: {command}'

        result.success = status == 'SUCCESS'
        result.message = message

        if status == 'SUCCESS':
            goal_handle.succeed()
        elif status == 'CANCELED':
            goal_handle.canceled()
        else:
            goal_handle.abort()

        self.get_logger().info(
            f'Mission finished | status={status} | {message}'
        )
        return result

    async def execute_collect_sequence(
        self,
        goal_handle,
        feedback,
    ) -> tuple[str, str]:
        target_x = float(goal_handle.request.x)
        target_y = float(goal_handle.request.y)

        feedback.status = (
            f'Navigating to stone area: x={target_x:.3f}, y={target_y:.3f}'
        )
        feedback.progress = 10.0
        goal_handle.publish_feedback(feedback)

        nav_status = await self.navigate_to(
            target_x,
            target_y,
            goal_handle,
        )
        if nav_status != 'SUCCESS':
            return nav_status, 'Navigation did not complete.'

        feedback.status = 'Aligning rover with stone'
        feedback.progress = 45.0
        goal_handle.publish_feedback(feedback)

        align_status, align_message = await self.call_rover_action(
            client=self.align_client,
            server_name='/align_stone',
            command='align',
            parent_goal_handle=goal_handle,
        )
        if align_status != 'SUCCESS':
            return align_status, f'Alignment failed: {align_message}'

        feedback.status = 'Picking stone and placing it in collection bin'
        feedback.progress = 70.0
        goal_handle.publish_feedback(feedback)

        collect_status, collect_message = await self.call_rover_action(
            client=self.collect_client,
            server_name='/collect_stone',
            command='collect',
            parent_goal_handle=goal_handle,
        )
        if collect_status != 'SUCCESS':
            return collect_status, f'Arm collection failed: {collect_message}'

        feedback.status = 'Stone collected; arm returned home'
        feedback.progress = 100.0
        goal_handle.publish_feedback(feedback)

        return 'SUCCESS', (
            'Navigation, alignment, collection, and home return completed.'
        )

    async def execute_return_sequence(
        self,
        goal_handle,
        feedback,
    ) -> tuple[str, str]:
        target_x = 0.0
        target_y = 0.0

        feedback.status = f'Returning to home base: x={target_x:.3f}, y={target_y:.3f}'
        feedback.progress = 10.0
        goal_handle.publish_feedback(feedback)

        nav_status = await self.navigate_to(
            target_x,
            target_y,
            goal_handle,
        )
        if nav_status != 'SUCCESS':
            return nav_status, 'Navigation to home failed.'

        feedback.status = 'Successfully returned home.'
        feedback.progress = 100.0
        goal_handle.publish_feedback(feedback)

        return 'SUCCESS', 'Return to home (0.0, 0.0) completed.'

    async def navigate_to(
        self,
        x: float,
        y: float,
        parent_goal_handle,
    ) -> str:
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Nav2 action server is unavailable.')
            return 'FAILED'

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0

        send_future = self.nav_client.send_goal_async(goal)
        while rclpy.ok() and not send_future.done():
            if parent_goal_handle.is_cancel_requested:
                return 'CANCELED'
            time.sleep(0.05)

        nav_handle = send_future.result()
        if nav_handle is None or not nav_handle.accepted:
            return 'FAILED'

        result_future = nav_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            if parent_goal_handle.is_cancel_requested:
                cancel_future = nav_handle.cancel_goal_async()
                while rclpy.ok() and not cancel_future.done():
                    time.sleep(0.05)
                return 'CANCELED'
            time.sleep(0.05)

        wrapped_result = result_future.result()
        if (
            wrapped_result is not None
            and wrapped_result.status == GoalStatus.STATUS_SUCCEEDED
        ):
            return 'SUCCESS'

        return 'FAILED'

    async def call_rover_action(
        self,
        client: ActionClient,
        server_name: str,
        command: str,
        parent_goal_handle,
    ) -> tuple[str, str]:
        if not client.wait_for_server(timeout_sec=5.0):
            return 'FAILED', f'{server_name} server is unavailable.'

        goal = RoverCommand.Goal()
        goal.command = command

        send_future = client.send_goal_async(goal)
        while rclpy.ok() and not send_future.done():
            if parent_goal_handle.is_cancel_requested:
                return 'CANCELED', 'Parent mission canceled.'
            time.sleep(0.05)

        child_handle = send_future.result()
        if child_handle is None or not child_handle.accepted:
            return 'FAILED', f'{server_name} rejected the goal.'

        result_future = child_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            if parent_goal_handle.is_cancel_requested:
                cancel_future = child_handle.cancel_goal_async()
                while rclpy.ok() and not cancel_future.done():
                    time.sleep(0.05)
                return 'CANCELED', 'Parent mission canceled.'
            time.sleep(0.05)

        wrapped_result = result_future.result()
        if wrapped_result is None:
            return 'FAILED', f'{server_name} returned no result.'

        child_result = wrapped_result.result
        if (
            wrapped_result.status == GoalStatus.STATUS_SUCCEEDED
            and child_result.success
        ):
            return 'SUCCESS', child_result.message

        return 'FAILED', child_result.message


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LocalTaskPlanner()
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