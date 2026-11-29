#!/usr/bin/env python3
"""
6-DOF Stone Collection Task Planner (`arm_task_planner.py`)

Lightweight, clean pick-and-place sequencer for the 6-DOF MKS CAN Arm + Dynamixel Gripper:
  1. Wait for a stable stone PointStamped (from D455 `/rover/stone_3d_point`).
  2. Transform stone coordinates to `base_link`.
  3. Move to Approach point above stone `(X, Y, Z + approach_height)` via `/arm/ik_target`.
  4. (Optional: if `use_tof_alignment=True`) Fine-align XY & Z using Eye-in-Hand VL53L8CX ToF (`/vl53l8cx/points`).
  5. Move down to Grasp point `(X, Y, Z)`.
  6. Close Gripper (`gripper_left_joint`).
  7. Lift stone `(X, Y, Z + lift_height)`.
  8. Move 6-DOF arm to Collection Bin (`drop_pose_csv`).
  9. Open Gripper to release stone.
 10. Return 6-DOF arm to Home (`home_pose_csv`).
"""

from __future__ import annotations

import json
import math
import os
import time
from typing import Dict, List, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float64
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from saps_interfaces.action import RoverCommand


class ArmTaskPlanner(Node):
    ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
    GRIPPER_JOINT = 'gripper_left_joint'

    def __init__(self) -> None:
        super().__init__('arm_task_planner')
        self.callback_group = ReentrantCallbackGroup()

        # -------------------------
        # Topics & Frames
        # -------------------------
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('stone_topic', '/rover/stone_3d_point')
        self.declare_parameter('ik_target_topic', '/arm/ik_target')
        self.declare_parameter('wrist_roll_topic', '/arm/wrist_roll_target')
        self.declare_parameter('ik_done_topic', '/calc_done')
        self.declare_parameter('arm_command_topic', '/arm/joint_commands')
        self.declare_parameter('arm_state_topic', '/arm/joint_states')
        self.declare_parameter('dxl_joint_state_topic', '/joint_states')
        self.declare_parameter('gripper_trajectory_topic', '/joint_trajectory_controller/joint_trajectory')
        self.declare_parameter('tof_points_topic', '/vl53l8cx/points')

        # -------------------------
        # Grasp & Motion Parameters
        # -------------------------
        self.declare_parameter('stone_wait_timeout', 5.0)
        self.declare_parameter('approach_height', 0.060)
        self.declare_parameter('lift_height', 0.080)
        self.declare_parameter('direct_move_time', 2.5)
        self.declare_parameter('max_joint_vel_deg_s', 40.0)

        # Eye-in-Hand VL53L8CX ToF Fine Alignment & 2D PCA Wrist Orientation
        self.declare_parameter('use_tof_alignment', False)
        self.declare_parameter('use_tof_wrist_rotation', True)
        self.declare_parameter('tof_tcp_offset_z', 0.046)  # 46mm from tof_link (0.051m) to gripper_tcp_link (0.097m)
        self.declare_parameter('realtime_replan_threshold_m', 0.012)  # Replan if target stone shifts >= 12mm
        self.declare_parameter('realtime_roll_threshold_rad', 0.087)  # Replan wrist roll if angle changes >= 5 deg

        # Gripper Positions [rad] (Measured on real AX-18 gripper: 0.20 max open ~ 1.5329 fully closed)
        self.declare_parameter('gripper_open', 0.20)
        self.declare_parameter('gripper_closed', 1.5329)
        self.declare_parameter('gripper_move_time', 1.5)

        # Dynamixel Grasp Detection (Present Load / Effort & Stall Feedback)
        # Note: AX-18 CW closing direction sets Bit 10 (1.024 base offset):
        #   - Empty / no load: raw effort ~= 1.024 (1.0), net load_ratio ~= 0.00
        #   - Firmly grasping object: raw effort ~= 1.50, net load_ratio ~= 0.476
        self.declare_parameter('check_grasp_feedback', True)
        self.declare_parameter('grasp_effort_threshold', 1.35)     # Raw effort >= 1.35 (between 1.0 empty and 1.5 firm grasp)
        self.declare_parameter('grasp_load_threshold', 0.32)       # Net torque load ratio >= 32% (after subtracting 1.024 CW bit)
        self.declare_parameter('grasp_min_position_margin', 0.05)  # Radian margin short of gripper_closed (1.5329) on object stall
        self.declare_parameter('abort_on_grasp_fail', False)       # If True, aborts collection when empty grasp is detected

        # Saved 6-DOF Arm Poses (6 comma-separated values in radians: j1,j2,j3,j4,j5,j6)
        self.declare_parameter('home_pose_csv', '0.0,0.0,0.0,0.0,0.0,0.0')
        self.declare_parameter('drop_pose_csv', '0.0,-0.35,0.70,0.80,0.40,0.0')
        self.declare_parameter(
            'custom_poses_file',
            '/home/a/saps_robot/saps_ws/src/saps_arm_can/config/saps_arm_custom_poses.json'
        )

        # Load parameters
        self.base_frame = str(self.get_parameter('base_frame').value)
        stone_topic = str(self.get_parameter('stone_topic').value)
        ik_target_topic = str(self.get_parameter('ik_target_topic').value)
        wrist_roll_topic = str(self.get_parameter('wrist_roll_topic').value)
        ik_done_topic = str(self.get_parameter('ik_done_topic').value)
        arm_command_topic = str(self.get_parameter('arm_command_topic').value)
        arm_state_topic = str(self.get_parameter('arm_state_topic').value)
        dxl_joint_state_topic = str(self.get_parameter('dxl_joint_state_topic').value)
        gripper_traj_topic = str(self.get_parameter('gripper_trajectory_topic').value)
        tof_points_topic = str(self.get_parameter('tof_points_topic').value)

        self.stone_wait_timeout = float(self.get_parameter('stone_wait_timeout').value)
        self.approach_height = float(self.get_parameter('approach_height').value)
        self.lift_height = float(self.get_parameter('lift_height').value)
        self.direct_move_time = float(self.get_parameter('direct_move_time').value)
        self.max_joint_vel_rad_s = math.radians(
            max(5.0, float(self.get_parameter('max_joint_vel_deg_s').value))
        )

        self.use_tof_alignment = bool(self.get_parameter('use_tof_alignment').value)
        self.use_tof_wrist_rotation = bool(self.get_parameter('use_tof_wrist_rotation').value)
        self.tof_tcp_offset_z = float(self.get_parameter('tof_tcp_offset_z').value)
        self.replan_threshold_m = float(self.get_parameter('realtime_replan_threshold_m').value)
        self.roll_threshold_rad = float(self.get_parameter('realtime_roll_threshold_rad').value)

        self.gripper_open = float(self.get_parameter('gripper_open').value)
        self.gripper_closed = float(self.get_parameter('gripper_closed').value)
        self.gripper_move_time = float(self.get_parameter('gripper_move_time').value)
        self.check_grasp_feedback = bool(self.get_parameter('check_grasp_feedback').value)
        self.grasp_effort_threshold = float(self.get_parameter('grasp_effort_threshold').value)
        self.grasp_load_threshold = float(self.get_parameter('grasp_load_threshold').value)
        self.grasp_min_position_margin = float(self.get_parameter('grasp_min_position_margin').value)
        self.abort_on_grasp_fail = bool(self.get_parameter('abort_on_grasp_fail').value)

        self.home_pose = self.parse_pose_csv(str(self.get_parameter('home_pose_csv').value))
        self.drop_pose = self.parse_pose_csv(str(self.get_parameter('drop_pose_csv').value))
        self.custom_poses_file = str(self.get_parameter('custom_poses_file').value)
        self.reload_custom_poses()

        # TF2
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)

        # Action Server & Publishers/Subscribers
        self.action_server = ActionServer(
            self,
            RoverCommand,
            '/collect_stone',
            execute_callback=self.execute_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group,
        )

        self.ik_target_pub = self.create_publisher(PointStamped, ik_target_topic, 10)
        self.wrist_roll_pub = self.create_publisher(Float64, wrist_roll_topic, 10)
        self.arm_cmd_pub = self.create_publisher(JointState, arm_command_topic, 10)
        self.gripper_pub = self.create_publisher(JointTrajectory, gripper_traj_topic, 10)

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
        self.arm_state_sub = self.create_subscription(
            JointState,
            arm_state_topic,
            self.arm_state_callback,
            10,
            callback_group=self.callback_group,
        )
        self.dxl_state_sub = self.create_subscription(
            JointState,
            dxl_joint_state_topic,
            self.dxl_state_callback,
            10,
            callback_group=self.callback_group,
        )
        self.tof_sub = self.create_subscription(
            PointCloud2,
            tof_points_topic,
            self.tof_callback,
            10,
            callback_group=self.callback_group,
        )

        # Runtime State
        self.is_waiting_for_stone = False
        self.is_tracking_stone = False
        self.latest_stone_point: Optional[np.ndarray] = None
        self.ik_done_received = False
        self.ik_success = False
        self.current_joints: Dict[str, float] = {}
        self.gripper_position: Optional[float] = None
        self.gripper_velocity: float = 0.0
        self.gripper_raw_effort: float = 0.0
        self.gripper_load_ratio: float = 0.0  # Normalized 0.0 ~ 1.0 (0% ~ 100% max torque)
        self.gripper_feedback_received: bool = False
        self.latest_tof_cloud: Optional[PointCloud2] = None
        self.current_wrist_roll_cmd: float = 0.0

        self.get_logger().info(
            f'6-DOF Arm Task Planner ready | Waiting for /collect_stone action '
            f'(ToF alignment: {self.use_tof_alignment})'
        )

    @staticmethod
    def parse_pose_csv(value: str) -> Optional[List[float]]:
        value = value.strip()
        if not value:
            return None
        parts = [p.strip() for p in value.split(',')]
        if len(parts) != 6:
            raise ValueError(f'Expected 6 comma-separated joint radians, got {len(parts)}: "{value}"')
        pose = [float(p) for p in parts]
        if not all(math.isfinite(v) for v in pose):
            raise ValueError('Pose CSV contains NaN or Inf.')
        return pose

    def reload_custom_poses(self) -> None:
        """Load custom saved 'home' and 'drop' poses from saps_arm_custom_poses.json if available."""
        if not os.path.exists(self.custom_poses_file):
            return
        try:
            with open(self.custom_poses_file, 'r', encoding='utf-8') as f:
                poses = json.load(f)
            if 'home' in poses and len(poses['home'].get('positions_rad', [])) == 6:
                self.home_pose = [float(x) for x in poses['home']['positions_rad']]
                deg_str = ', '.join(f'{math.degrees(r):+.1f}°' for r in self.home_pose)
                self.get_logger().info(f'Loaded Custom HOME pose from file: [{deg_str}]')
            if 'drop' in poses and len(poses['drop'].get('positions_rad', [])) == 6:
                self.drop_pose = [float(x) for x in poses['drop']['positions_rad']]
                deg_str = ', '.join(f'{math.degrees(r):+.1f}°' for r in self.drop_pose)
                self.get_logger().info(f'Loaded Custom DROP pose from file: [{deg_str}]')
        except Exception as exc:
            self.get_logger().warn(f'Failed to load custom poses file: {exc}')

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().warning('Stone collection cancel requested.')
        return CancelResponse.ACCEPT

    # ======================================================
    # Subscriber Callbacks
    # ======================================================
    def stone_callback(self, msg: PointStamped) -> None:
        if not (self.is_waiting_for_stone or self.is_tracking_stone):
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
            self.get_logger().warning(f'Stone TF transform failed: {exc}')
            return

        pt = np.array([transformed.point.x, transformed.point.y, transformed.point.z], dtype=float)
        if np.all(np.isfinite(pt)):
            self.latest_stone_point = pt
            self.is_waiting_for_stone = False

    def ik_done_callback(self, msg: Bool) -> None:
        self.ik_success = bool(msg.data)
        self.ik_done_received = True

    def arm_state_callback(self, msg: JointState) -> None:
        for i, (name, pos) in enumerate(zip(msg.name, msg.position)):
            if math.isfinite(pos):
                self.current_joints[name] = float(pos)
                if name == self.GRIPPER_JOINT:
                    self.gripper_position = float(pos)

    def dxl_state_callback(self, msg: JointState) -> None:
        """
        Parse Dynamixel AX-18 feedback from `/joint_states` (`joint_state_broadcaster`).
        AX-18 Protocol 1.0 `Present Load` (Address 40) encodes direction in Bit 10 (1024)
        and load magnitude in Bits 0..9 (0..1023 -> 0.0..1.023 when multiplied by 0.001).
        """
        if self.GRIPPER_JOINT not in msg.name:
            return
        idx = msg.name.index(self.GRIPPER_JOINT)
        if idx < len(msg.position) and math.isfinite(msg.position[idx]):
            self.gripper_position = float(msg.position[idx])
        if idx < len(msg.velocity) and math.isfinite(msg.velocity[idx]):
            self.gripper_velocity = float(msg.velocity[idx])
        if idx < len(msg.effort) and math.isfinite(msg.effort[idx]):
            eff = float(msg.effort[idx])
            self.gripper_raw_effort = abs(eff)
            raw_val = int(round(abs(eff) * 1000.0))
            if raw_val >= 1024:
                self.gripper_load_ratio = (raw_val & 0x3FF) / 1000.0
            else:
                self.gripper_load_ratio = min(1.023, abs(eff))
            self.gripper_feedback_received = True

    def tof_callback(self, msg: PointCloud2) -> None:
        self.latest_tof_cloud = msg

    # ======================================================
    # Pick & Place Execution Sequence
    # ======================================================
    async def execute_callback(self, goal_handle):
        result = RoverCommand.Result()
        feedback = RoverCommand.Feedback()

        if self.drop_pose is None or self.home_pose is None:
            return self.finish_failed(goal_handle, result, 'home_pose_csv and drop_pose_csv are required.')

        try:
            # 1. Acquire target coordinates
            feedback.status = 'Waiting for target stone coordinates'
            feedback.progress = 10.0
            goal_handle.publish_feedback(feedback)

            stone = await self.wait_for_stable_stone(goal_handle)
            if stone is None:
                return self.finish_failed(goal_handle, result, 'Target stone coordinate timeout.')

            grasp = stone.copy()
            approach = grasp.copy()
            approach[2] += self.approach_height

            # Reset wrist roll to neutral (0.0 rad) on initial approach
            self.current_wrist_roll_cmd = 0.0
            self.wrist_roll_pub.publish(Float64(data=0.0))

            # 2. Move to Approach point above stone (with real-time replanning if stone moves)
            feedback.status = 'Moving to approach position above stone (real-time tracking)'
            feedback.progress = 25.0
            goal_handle.publish_feedback(feedback)
            self.get_logger().info(f'[1/6] APPROACH -> ({approach[0]:.3f}, {approach[1]:.3f}, {approach[2]:.3f}) m')
            await self.command_gripper(self.gripper_open)
            self.is_tracking_stone = True
            if not await self.move_cartesian(
                approach,
                goal_handle,
                track_stone_offset_z=self.approach_height,
                track_tof_wrist_roll=False,
            ):
                return self.finish_failed(goal_handle, result, 'Approach IK/motion failed.')
            # Refresh grasp coordinate in case stone moved during approach
            if self.latest_stone_point is not None:
                grasp = self.latest_stone_point.copy()

            # 3. Optional: Eye-in-Hand VL53L8CX ToF Fine Alignment & 2D PCA Orientation
            if self.use_tof_alignment or self.use_tof_wrist_rotation:
                feedback.status = 'Analyzing stone position & 2D PCA orientation via VL53L8CX ToF'
                feedback.progress = 35.0
                goal_handle.publish_feedback(feedback)
                tof_result = self.analyze_stone_with_tof(grasp)
                if tof_result is not None:
                    refined_grasp, wrist_roll_rad = tof_result
                    if self.use_tof_alignment and refined_grasp is not None:
                        grasp = refined_grasp
                        self.get_logger().info(
                            f'[ToF XY/Z Aligned] Refined grasp -> ({grasp[0]:.3f}, {grasp[1]:.3f}, {grasp[2]:.3f}) m'
                        )
                    if self.use_tof_wrist_rotation and wrist_roll_rad is not None:
                        self.current_wrist_roll_cmd = wrist_roll_rad
                        self.wrist_roll_pub.publish(Float64(data=wrist_roll_rad))
                        self.get_logger().info(
                            f'[ToF 2D PCA] Target Wrist Roll (J6) -> {math.degrees(wrist_roll_rad):+.1f}° ({wrist_roll_rad:+.3f} rad)'
                        )

            # 4. Descend to Grasp point while simultaneously rotating wrist & tracking ToF PCA in real time
            feedback.status = 'Descending to grasp position (simultaneous wrist rotation & replanning)'
            feedback.progress = 45.0
            goal_handle.publish_feedback(feedback)
            self.get_logger().info(
                f'[2/6] GRASP -> ({grasp[0]:.3f}, {grasp[1]:.3f}, {grasp[2]:.3f}) m | '
                f'J6 Roll={math.degrees(self.current_wrist_roll_cmd):+.1f}°'
            )
            if not await self.move_cartesian(
                grasp,
                goal_handle,
                track_stone_offset_z=0.0,
                track_tof_wrist_roll=self.use_tof_wrist_rotation,
            ):
                return self.finish_failed(goal_handle, result, 'Grasp descent failed.')
            self.is_tracking_stone = False

            # 5. Close Gripper & Verify Grasp via Dynamixel Load/Position Feedback
            feedback.status = 'Closing gripper & verifying object grasp'
            feedback.progress = 60.0
            goal_handle.publish_feedback(feedback)
            self.get_logger().info('[3/6] CLOSE GRIPPER')
            grasp_ok = await self.command_gripper(self.gripper_closed, check_grasp=self.check_grasp_feedback)
            if not grasp_ok and self.abort_on_grasp_fail:
                await self.command_gripper(self.gripper_open, check_grasp=False)
                return self.finish_failed(goal_handle, result, 'Gripper failed to grasp object (empty close detected).')

            # 6. Lift Stone vertically
            lift = grasp.copy()
            lift[2] += self.lift_height
            feedback.status = 'Lifting stone'
            feedback.progress = 72.0
            goal_handle.publish_feedback(feedback)
            self.get_logger().info(f'[4/6] LIFT -> ({lift[0]:.3f}, {lift[1]:.3f}, {lift[2]:.3f}) m')
            if not await self.move_cartesian(lift, goal_handle):
                return self.finish_failed(goal_handle, result, 'Lift motion failed.')

            # 7. Move to Collection Bin & Release
            self.reload_custom_poses()
            feedback.status = 'Moving to collection bin'
            feedback.progress = 85.0
            goal_handle.publish_feedback(feedback)
            self.get_logger().info('[5/6] MOVE TO COLLECTION BIN & RELEASE')
            if not await self.command_arm_pose(self.drop_pose, self.direct_move_time, goal_handle):
                return self.finish_failed(goal_handle, result, 'Collection bin motion failed.')
            await self.command_gripper(self.gripper_open)

            # 8. Return to Home Pose
            feedback.status = 'Returning to home pose'
            feedback.progress = 95.0
            goal_handle.publish_feedback(feedback)
            self.get_logger().info('[6/6] RETURN HOME')
            if not await self.command_arm_pose(self.home_pose, self.direct_move_time, goal_handle):
                return self.finish_failed(goal_handle, result, 'Return home motion failed.')

            feedback.status = 'Stone collection complete'
            feedback.progress = 100.0
            goal_handle.publish_feedback(feedback)

            goal_handle.succeed()
            result.success = True
            result.message = 'Stone collected and returned home.'
            self.get_logger().info(result.message)
            return result

        finally:
            self.is_waiting_for_stone = False
            self.is_tracking_stone = False

    def finish_failed(self, goal_handle, result, message: str):
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.message = 'Stone collection canceled.'
        else:
            goal_handle.abort()
            result.message = message
        result.success = False
        self.get_logger().error(result.message)
        return result

    # ======================================================
    # Helper Routines (ToF 2D PCA Orientation, Real-Time Replanning IK Request, Quintic Joint Move)
    # ======================================================
    def analyze_stone_with_tof(
        self,
        current_grasp: Optional[np.ndarray] = None,
    ) -> Optional[tuple[Optional[np.ndarray], Optional[float]]]:
        """
        Use Eye-in-Hand VL53L8CX 8x8 point cloud to:
          1. Compute 3D centroid of the protruding stone cluster in `base_link`.
          2. Extract 2D Principal Component Analysis (PCA / second central moments)
             in `tof_link` XY plane to determine the stone's major-axis orientation angle,
             and compute the optimal Joint 6 wrist roll angle so the gripper fingers grasp
             across the narrow width of the stone.
        """
        if self.latest_tof_cloud is None:
            return None

        try:
            pts = list(point_cloud2.read_points(
                self.latest_tof_cloud,
                field_names=('x', 'y', 'z'),
                skip_nans=True,
            ))
            if len(pts) < 3:
                return None

            arr = np.array([[float(p[0]), float(p[1]), float(p[2])] for p in pts], dtype=float)
            depths = np.linalg.norm(arr, axis=1)

            # Foreground segmentation: pixels at least 12mm closer than median floor depth
            # (with fallback to closest 20% pixels)
            median_floor_depth = float(np.median(depths))
            fg_mask = depths <= (median_floor_depth - 0.012)
            if np.count_nonzero(fg_mask) < 3:
                cutoff = np.percentile(depths, 20.0)
                fg_mask = depths <= cutoff

            stone_cluster = arr[fg_mask]
            if len(stone_cluster) < 3:
                return None

            centroid_tof = np.mean(stone_cluster, axis=0)

            # 1. Compute 2D PCA / Image Central Moments in tof_link XY plane
            xy_centered = stone_cluster[:, :2] - centroid_tof[:2]
            mu20 = float(np.mean(xy_centered[:, 0] ** 2))
            mu02 = float(np.mean(xy_centered[:, 1] ** 2))
            mu11 = float(np.mean(xy_centered[:, 0] * xy_centered[:, 1]))

            # Principal major axis angle theta in [-pi/2, +pi/2] relative to current tool frame
            theta_local = 0.5 * math.atan2(2.0 * mu11, mu20 - mu02)

            # Add relative delta to current joint6 position and fold into symmetric [-pi/2, +pi/2]
            # (since parallel-jaw gripper is 180-deg symmetric)
            curr_j6 = self.current_joints.get('joint6', self.current_wrist_roll_cmd)
            target_j6 = curr_j6 + theta_local
            while target_j6 > math.pi / 2.0:
                target_j6 -= math.pi
            while target_j6 < -math.pi / 2.0:
                target_j6 += math.pi

            # 2. Optional 3D Centroid transform to base_link
            refined_base_pt: Optional[np.ndarray] = None
            if current_grasp is not None and self.use_tof_alignment:
                pt_msg = PointStamped()
                pt_msg.header = self.latest_tof_cloud.header
                pt_msg.point.x = float(centroid_tof[0])
                pt_msg.point.y = float(centroid_tof[1])
                pt_msg.point.z = float(centroid_tof[2])

                tf = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    pt_msg.header.frame_id or 'tof_link',
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.10),
                )
                pt_base = do_transform_point(pt_msg, tf)
                refined_base_pt = np.array([pt_base.point.x, pt_base.point.y, pt_base.point.z], dtype=float)

            return refined_base_pt, float(target_j6)
        except Exception as exc:
            self.get_logger().warning(f'ToF 2D PCA analysis skipped: {exc}')
            return None

    async def wait_for_stable_stone(self, goal_handle) -> Optional[np.ndarray]:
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

    def _publish_ik_target(self, target: np.ndarray) -> None:
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.point.x = float(target[0])
        msg.point.y = float(target[1])
        msg.point.z = float(target[2])
        self.ik_target_pub.publish(msg)

    async def move_cartesian(
        self,
        target: np.ndarray,
        goal_handle,
        track_stone_offset_z: Optional[float] = None,
        track_tof_wrist_roll: bool = False,
    ) -> bool:
        """
        Command Cartesian motion to `target` via `/arm/ik_target` and continuously
        monitor for stone motion or ToF 2D PCA wrist orientation updates in-flight,
        triggering C^2-smooth Quintic trajectory replanning in real time.
        """
        self.ik_done_received = False
        self.ik_success = False

        active_target = target.copy()
        self._publish_ik_target(active_target)
        last_replan_time = time.monotonic()
        start = last_replan_time

        while rclpy.ok() and not self.ik_done_received:
            if goal_handle.is_cancel_requested:
                return False
            now = time.monotonic()
            if now - start > 15.0:
                self.get_logger().error('Timed out waiting for /calc_done from ik_controller_dh.')
                return False

            # Throttle dynamic replanning checks to 5Hz (every 0.20s)
            if now - last_replan_time >= 0.20:
                # A. Real-time wrist roll (J6) replanning from VL53L8CX 2D PCA during descent
                if track_tof_wrist_roll and self.latest_tof_cloud is not None:
                    tof_res = self.analyze_stone_with_tof(None)
                    if tof_res is not None and tof_res[1] is not None:
                        new_roll = tof_res[1]
                        if abs(new_roll - self.current_wrist_roll_cmd) >= self.roll_threshold_rad:
                            self.current_wrist_roll_cmd = new_roll
                            self.wrist_roll_pub.publish(Float64(data=new_roll))
                            last_replan_time = now

                # B. Real-time Cartesian target replanning if the stone moves
                if track_stone_offset_z is not None and self.latest_stone_point is not None:
                    candidate = self.latest_stone_point.copy()
                    candidate[2] += track_stone_offset_z
                    shift = float(np.linalg.norm(candidate - active_target))
                    if shift >= self.replan_threshold_m:
                        active_target = candidate
                        self.get_logger().info(
                            f'[Real-Time Target Replan] Stone moved by {shift*1000:.1f}mm -> '
                            f'new target=({active_target[0]:.3f}, {active_target[1]:.3f}, {active_target[2]:.3f}) m'
                        )
                        self._publish_ik_target(active_target)
                        last_replan_time = now
                        start = now  # extend timeout window on replan

            time.sleep(0.03)

        return self.ik_success

    async def command_gripper(self, position_rad: float, check_grasp: bool = False) -> bool:
        """
        Send target position to Dynamixel gripper (`gripper_left_joint`).
        When `check_grasp=True`, monitors real-time Dynamixel `Present Load` (`effort`) and
        finger stall position to determine whether an object was successfully grasped.
        """
        traj = JointTrajectory()
        traj.joint_names = [self.GRIPPER_JOINT]
        pt = JointTrajectoryPoint()
        pt.positions = [float(position_rad)]
        pt.time_from_start.sec = int(self.gripper_move_time)
        pt.time_from_start.nanosec = int((self.gripper_move_time % 1.0) * 1e9)
        traj.points.append(pt)
        self.gripper_pub.publish(traj)

        wait_dur = max(0.3, self.gripper_move_time)
        if not check_grasp:
            time.sleep(wait_dur)
            return True

        # Monitor load & position during closing motion (0.20 open -> 1.5329 closed)
        t0 = time.monotonic()
        peak_load = 0.0
        peak_raw_effort = 0.0
        while (time.monotonic() - t0) < (wait_dur + 0.3):
            if self.gripper_load_ratio > peak_load:
                peak_load = self.gripper_load_ratio
            if self.gripper_raw_effort > peak_raw_effort:
                peak_raw_effort = self.gripper_raw_effort

            is_loaded = (
                self.gripper_raw_effort >= self.grasp_effort_threshold
                or self.gripper_load_ratio >= self.grasp_load_threshold
            )
            # Early grasp confirmation if load exceeds threshold after initial 0.4s movement
            if (time.monotonic() - t0) >= 0.4 and is_loaded:
                pos_val = self.gripper_position if self.gripper_position is not None else 0.0
                self.get_logger().info(
                    f'[GRASP CONFIRMED] Object grasped! effort={self.gripper_raw_effort:.2f} '
                    f'(>= {self.grasp_effort_threshold:.2f}, net load={self.gripper_load_ratio*100:.1f}%), '
                    f'pos={pos_val:.3f} rad'
                )
                time.sleep(max(0.1, wait_dur - (time.monotonic() - t0)))
                return True
            time.sleep(0.05)

        # Post-close verification (Effort/Load check + Position stall check)
        curr_pos = self.gripper_position
        load_ok = (
            peak_raw_effort >= self.grasp_effort_threshold
            or peak_load >= self.grasp_load_threshold
        )
        # Direction-agnostic stall check: stopped short of gripper_closed by at least grasp_min_position_margin
        if self.gripper_closed > self.gripper_open:
            # Closing increases angle (0.20 -> 1.5329): stalled if curr_pos < 1.5329 - margin
            stall_ok = (
                curr_pos is not None
                and curr_pos < (self.gripper_closed - self.grasp_min_position_margin)
            )
        else:
            stall_ok = (
                curr_pos is not None
                and curr_pos > (self.gripper_closed + self.grasp_min_position_margin)
            )

        if not self.gripper_feedback_received:
            self.get_logger().info(
                '[GRIPPER] Simulation / no Dynamixel load feedback detected -> proceeding.'
            )
            return True

        pos_str = f'{curr_pos:.4f} rad ({math.degrees(curr_pos):+.1f}°)' if curr_pos is not None else 'N/A'
        if load_ok or stall_ok:
            reason = 'Effort/Load threshold exceeded' if load_ok else 'Finger stalled on object before full close'
            self.get_logger().info(
                f'[GRASP CONFIRMED] {reason} | Peak effort={peak_raw_effort:.2f} '
                f'(net load={peak_load*100:.1f}%), Final Pos={pos_str}'
            )
            return True

        self.get_logger().warning(
            f'[GRASP MISSED] Gripper closed completely without resistance! '
            f'Peak effort={peak_raw_effort:.2f} (< {self.grasp_effort_threshold:.2f}), Final Pos={pos_str}'
        )
        return False

    async def command_arm_pose(self, q_goal: List[float], duration: float, goal_handle) -> bool:
        """Stream a Minimum-Jerk Quintic trajectory directly to `/arm/joint_commands`."""
        q_start = [self.current_joints.get(j, 0.0) for j in self.ARM_JOINTS]
        q_start_arr = np.array(q_start, dtype=float)
        q_goal_arr = np.array(q_goal, dtype=float)
        delta_q = q_goal_arr - q_start_arr

        max_delta_rad = float(np.max(np.abs(delta_q)))
        effective_duration = max(duration, (1.875 * max_delta_rad) / self.max_joint_vel_rad_s)

        rate_hz = 30.0
        dt = 1.0 / rate_hz
        steps = max(2, int(round(effective_duration / dt)))
        t0 = time.monotonic()

        for step in range(1, steps + 1):
            if goal_handle.is_cancel_requested or not rclpy.ok():
                return False
            tau = min(1.0, step / float(steps))
            s = 10.0 * (tau ** 3) - 15.0 * (tau ** 4) + 6.0 * (tau ** 5)
            q_step = (q_start_arr + s * delta_q).tolist()

            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(self.ARM_JOINTS)
            msg.position = q_step
            self.arm_cmd_pub.publish(msg)

            sleep_dur = (t0 + step * dt) - time.monotonic()
            if sleep_dur > 0.0:
                time.sleep(sleep_dur)

        return True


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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
