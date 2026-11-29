#!/usr/bin/env python3
"""
6-DOF Analytical Inverse Kinematics & Minimum-Jerk Trajectory Controller (`ik_controller_dh.py`)

Matches `saps_robot.xacro` 6-DOF MKS CAN Arm:
- Base offset (`base_link` -> `arm_base_link`): X = +0.095 m, Y = 0.0 m, Z = +0.080 m
- J1 (`joint1`, Base Yaw, Z-axis):       dZ = +0.098 m
- J2 (`joint2`, Shoulder Pitch, Y-axis): dY = +0.072 m, dZ = +0.052 m (Z_J2 = 0.230 m)
- J3 (`joint3`, Elbow Pitch, Y-axis):    dY = -0.072 m, L2 = 0.200 m
- J4 (`joint4`, Forearm Pitch, Y-axis):  dY = +0.0485 m, L3 = 0.200 m
- J5 (`joint5`, Wrist Pitch, Y-axis):    dY = -0.0485 m, L4 = 0.100 m
- J6 (`joint6`, Wrist Roll, Z-axis):     dZ = +0.091 m
- Gripper TCP (`gripper_tcp_link`):      dZ = +0.097 m (L5 = 0.188 m)

Because Y-offsets sum to zero (+0.072 - 0.072 + 0.0485 - 0.0485 = 0.000 m) and J2~J5 all
rotate around parallel Y axes, the TCP lies strictly in the J1 radial-vertical plane:
  r = L2*sin(a2) + L3*sin(a3) + L4*sin(a4) + L5*sin(a5)
  z = Z_J2 + L2*cos(a2) + L3*cos(a3) + L4*cos(a4) + L5*cos(a5)
where a_k = sum_{i=2..k} q_i is the cumulative pitch angle from the vertical +Z axis.

Features:
- Analytical 6-DOF IK solver with 3D URDF FK verification
- Quintic polynomial (5th-order Minimum-Jerk) trajectory interpolation
- Direct streaming to `/arm/joint_commands` (`mks_can_bridge_node`)
"""

from __future__ import annotations

import math
import threading
import time
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64


class SixDofIkController(Node):
    JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

    def __init__(self) -> None:
        super().__init__('dh_ik_controller')

        # -------------------------
        # Topics & Frames
        # -------------------------
        self.declare_parameter('target_topic', '/arm/ik_target')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('joint_state_topic', '/arm/joint_states')
        self.declare_parameter('arm_command_topic', '/arm/joint_commands')
        self.declare_parameter('calc_done_topic', '/calc_done')

        # -------------------------
        # 6-DOF URDF Kinematic Dimensions [m]
        # -------------------------
        self.declare_parameter('base_x', 0.095)
        self.declare_parameter('base_y', 0.000)
        self.declare_parameter('z_j2', 0.230)  # 0.080 + 0.098 + 0.052
        self.declare_parameter('l2', 0.200)
        self.declare_parameter('l3', 0.200)
        self.declare_parameter('l4', 0.100)
        self.declare_parameter('l5', 0.188)    # 0.091 + 0.097

        # -------------------------
        # Tool Pitch & Redundancy Search Parameters
        # Tool pitch is measured from the horizontal plane:
        #   0 deg = horizontal forward, -90 deg = vertical straight down
        # -------------------------
        self.declare_parameter('preferred_pitch_deg', -85.0)
        self.declare_parameter('pitch_min_deg', -95.0)
        self.declare_parameter('pitch_max_deg', -30.0)
        self.declare_parameter('pitch_step_deg', 2.5)
        self.declare_parameter('fk_error_tolerance', 1.0e-3)

        # Wrist roll (joint6) handling
        self.declare_parameter('hold_current_joint6', True)
        self.declare_parameter('default_joint6_value', 0.0)
        self.declare_parameter('wrist_roll_topic', '/arm/wrist_roll_target')

        # -------------------------
        # Minimum-Jerk (Quintic) Trajectory Parameters
        # -------------------------
        self.declare_parameter('use_quintic_spline', True)
        self.declare_parameter('move_time', 2.0)               # Minimum base move time [sec]
        self.declare_parameter('max_joint_vel_deg_s', 40.0)    # Auto-scales duration on far moves [deg/s]
        self.declare_parameter('trajectory_rate_hz', 30.0)

        # -------------------------
        # Joint Limits [rad] (matching saps_robot.xacro)
        # -------------------------
        self.declare_parameter('joint1_min', -3.1416)
        self.declare_parameter('joint1_max', 3.1416)
        self.declare_parameter('joint2_min', -2.0944)  # +-120 deg safe range
        self.declare_parameter('joint2_max', 2.0944)
        self.declare_parameter('joint3_min', -2.4435)
        self.declare_parameter('joint3_max', 2.4435)
        self.declare_parameter('joint4_min', -2.4435)
        self.declare_parameter('joint4_max', 2.4435)
        self.declare_parameter('joint5_min', -2.2689)
        self.declare_parameter('joint5_max', 2.2689)
        self.declare_parameter('joint6_min', -3.1416)
        self.declare_parameter('joint6_max', 3.1416)

        # Load parameters
        self.target_topic = str(self.get_parameter('target_topic').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        joint_state_topic = str(self.get_parameter('joint_state_topic').value)
        arm_command_topic = str(self.get_parameter('arm_command_topic').value)
        calc_done_topic = str(self.get_parameter('calc_done_topic').value)

        self.base_x = float(self.get_parameter('base_x').value)
        self.base_y = float(self.get_parameter('base_y').value)
        self.z_j2 = float(self.get_parameter('z_j2').value)
        self.l2 = float(self.get_parameter('l2').value)
        self.l3 = float(self.get_parameter('l3').value)
        self.l4 = float(self.get_parameter('l4').value)
        self.l5 = float(self.get_parameter('l5').value)

        self.preferred_pitch_deg = float(self.get_parameter('preferred_pitch_deg').value)
        self.pitch_min_deg = float(self.get_parameter('pitch_min_deg').value)
        self.pitch_max_deg = float(self.get_parameter('pitch_max_deg').value)
        self.pitch_step_deg = max(0.5, float(self.get_parameter('pitch_step_deg').value))
        self.fk_error_tolerance = float(self.get_parameter('fk_error_tolerance').value)

        self.hold_current_joint6 = bool(self.get_parameter('hold_current_joint6').value)
        self.joint6_value = float(self.get_parameter('default_joint6_value').value)
        self.desired_joint6_override: Optional[float] = None
        wrist_roll_topic = str(self.get_parameter('wrist_roll_topic').value)

        self.use_quintic_spline = bool(self.get_parameter('use_quintic_spline').value)
        self.move_time = max(0.2, float(self.get_parameter('move_time').value))
        self.max_joint_vel_rad_s = math.radians(
            max(5.0, float(self.get_parameter('max_joint_vel_deg_s').value))
        )
        self.trajectory_rate_hz = max(10.0, float(self.get_parameter('trajectory_rate_hz').value))

        self.joint_limits: List[Tuple[float, float]] = [
            (float(self.get_parameter(f'joint{i}_min').value), float(self.get_parameter(f'joint{i}_max').value))
            for i in range(1, 7)
        ]

        # Publishers & Subscribers
        self.arm_cmd_pub = self.create_publisher(JointState, arm_command_topic, 10)
        self.calc_done_pub = self.create_publisher(Bool, calc_done_topic, 10)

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
        self.wrist_roll_sub = self.create_subscription(
            Float64,
            wrist_roll_topic,
            self.wrist_roll_callback,
            10,
        )

        self.current_joints: Optional[List[float]] = None
        self.last_target_xyz: Optional[Tuple[float, float, float]] = None

        # Real-time 30Hz C^2-continuous Quintic Trajectory Replanning state
        self.traj_lock = threading.Lock()
        self.traj_active = False
        self.traj_t0 = 0.0
        self.traj_duration = 1.0
        self.traj_coeffs: Optional[np.ndarray] = None  # shape (6, 6): a0..a5 per joint
        self.traj_q_goal: Optional[np.ndarray] = None
        self.cmd_q = np.zeros(6, dtype=float)
        self.cmd_v = np.zeros(6, dtype=float)
        self.cmd_a = np.zeros(6, dtype=float)
        self.cmd_initialized = False

        dt = 1.0 / self.trajectory_rate_hz
        self.traj_timer = self.create_timer(dt, self._trajectory_timer_callback)

        self.get_logger().info(
            f'6-DOF IK Controller ready | target={self.target_topic} -> cmd={arm_command_topic} | '
            f'L=[{self.l2:.3f}, {self.l3:.3f}, {self.l4:.3f}, {self.l5:.3f}] m | '
            f'Quintic Spline={self.use_quintic_spline} ({self.move_time:.1f}s @ {self.trajectory_rate_hz:.0f}Hz)'
        )

    # ======================================================
    # ROS Callbacks
    # ======================================================
    def joint_state_callback(self, msg: JointState) -> None:
        try:
            q = [float(msg.position[msg.name.index(j)]) for j in self.JOINT_NAMES]
        except (ValueError, IndexError):
            return

        if all(math.isfinite(v) for v in q):
            self.current_joints = q
            if not self.cmd_initialized:
                self.cmd_q = np.array(q, dtype=float)
                self.cmd_initialized = True
            if self.hold_current_joint6 and self.desired_joint6_override is None:
                lo, hi = self.joint_limits[5]
                if lo <= q[5] <= hi:
                    self.joint6_value = q[5]

    def wrist_roll_callback(self, msg: Float64) -> None:
        """Update target wrist roll (Joint 6). Applied together with the next or active IK motion."""
        val = float(msg.data)
        if not math.isfinite(val):
            return
        lo, hi = self.joint_limits[5]
        clamped = max(lo, min(hi, self.wrap_angle(val)))
        self.desired_joint6_override = clamped
        self.joint6_value = clamped

        with self.traj_lock:
            is_active = self.traj_active
            q_goal_curr = self.traj_q_goal.copy() if self.traj_q_goal is not None else None

        if is_active and q_goal_curr is not None:
            # Only trigger replan if target J6 has meaningfully changed (>= 3 deg)
            if abs(clamped - q_goal_curr[5]) >= math.radians(3.0):
                q_goal_curr[5] = clamped
                self.get_logger().info(
                    f'[Wrist Roll Replan] Dynamic J6 target -> {math.degrees(clamped):+.1f}° ({clamped:+.3f} rad)'
                )
                self.execute_motion(q_goal_curr.tolist(), self.move_time)

    def target_callback(self, msg: PointStamped) -> None:
        source_frame = msg.header.frame_id.strip()
        if source_frame and source_frame != self.base_frame:
            self.get_logger().error(
                f'Target frame_id="{source_frame}" does not match base_frame="{self.base_frame}".'
            )
            self.calc_done_pub.publish(Bool(data=False))
            return

        x, y, z = float(msg.point.x), float(msg.point.y), float(msg.point.z)
        if not all(math.isfinite(v) for v in (x, y, z)):
            self.get_logger().error('Target PointStamped contains NaN or Inf.')
            self.calc_done_pub.publish(Bool(data=False))
            return

        solution = self.solve_ik(x, y, z)
        if solution is None:
            self.get_logger().error(
                f'No valid 6-DOF IK solution for target=({x:.4f}, {y:.4f}, {z:.4f}) m'
            )
            self.calc_done_pub.publish(Bool(data=False))
            return

        q_target, pitch_deg, fk_error = solution
        self.last_target_xyz = (x, y, z)
        deg_str = ', '.join(f'J{i+1}:{math.degrees(v):+6.1f}°' for i, v in enumerate(q_target))
        self.get_logger().info(
            f'IK Solved -> [{deg_str}] | pitch={pitch_deg:.1f}° | FK err={fk_error*1000:.2f} mm'
        )

        # Execute or smoothly replan trajectory in-flight
        self.execute_motion(q_target, self.move_time)

    # ======================================================
    # 6-DOF Analytical Inverse Kinematics & 3D FK Verification
    # ======================================================
    @staticmethod
    def wrap_angle(angle: float) -> float:
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def check_limits(self, q: List[float]) -> bool:
        tol = 1.0e-6
        return all(
            lo - tol <= val <= hi + tol
            for val, (lo, hi) in zip(q, self.joint_limits)
        )

    def fk_position(self, q: List[float]) -> np.ndarray:
        """Closed-form 3D TCP position in `base_link` (identical to URDF matrix chain)."""
        q1, q2, q3, q4, q5, _ = q
        a2 = q2
        a3 = q2 + q3
        a4 = q2 + q3 + q4
        a5 = q2 + q3 + q4 + q5

        r = (
            self.l2 * math.sin(a2)
            + self.l3 * math.sin(a3)
            + self.l4 * math.sin(a4)
            + self.l5 * math.sin(a5)
        )
        z = (
            self.z_j2
            + self.l2 * math.cos(a2)
            + self.l3 * math.cos(a3)
            + self.l4 * math.cos(a4)
            + self.l5 * math.cos(a5)
        )
        x = self.base_x + r * math.cos(q1)
        y = self.base_y + r * math.sin(q1)
        return np.array([x, y, z], dtype=float)

    def solve_for_pitch(
        self,
        x: float,
        y: float,
        z: float,
        pitch_from_horiz_deg: float,
    ) -> List[Tuple[List[float], float]]:
        """
        Solve 6-DOF joint angles for a given tool pitch angle (relative to horizontal).
        - pitch_from_horiz_deg = -90° -> phi = 180° (pointing straight down -Z)
        - pitch_from_horiz_deg =   0° -> phi =  90° (pointing horizontal forward +r)
        """
        dx = x - self.base_x
        dy = y - self.base_y
        r_target = math.hypot(dx, dy)
        q1 = self.wrap_angle(math.atan2(dy, dx))

        # Cumulative pitch angle from vertical +Z axis:
        phi = (math.pi / 2.0) - math.radians(pitch_from_horiz_deg)

        # Wrist pitch center (J5) in radial-vertical plane relative to J2:
        r5 = r_target - self.l5 * math.sin(phi)
        z5 = (z - self.z_j2) - self.l5 * math.cos(phi)

        # Sweep forearm cumulative pitch angle alpha4 = q2 + q3 + q4 between
        # the direct J2->J5 bearing and the final tool pitch phi.
        bearing_j5 = math.atan2(r5, z5)
        solutions: List[Tuple[List[float], float]] = []

        # Sample alpha4 weights w in [0.25, 0.85] for smooth arch configurations
        for w in (0.35, 0.45, 0.55, 0.65, 0.75, 0.25, 0.85):
            alpha4 = bearing_j5 + w * (phi - bearing_j5)

            # J4 position relative to J2
            r4 = r5 - self.l4 * math.sin(alpha4)
            z4 = z5 - self.l4 * math.cos(alpha4)

            dist_sq = r4 * r4 + z4 * z4
            cos_q3 = (dist_sq - self.l2 * self.l2 - self.l3 * self.l3) / (2.0 * self.l2 * self.l3)
            if abs(cos_q3) > 1.0 + 1.0e-7:
                continue

            cos_q3 = max(-1.0, min(1.0, cos_q3))
            sin_q3_abs = math.sqrt(max(0.0, 1.0 - cos_q3 * cos_q3))

            # Prefer elbow-up (+sin_q3_abs) first, then elbow-down (-sin_q3_abs)
            for elbow_sign in (1.0, -1.0):
                q3 = math.atan2(elbow_sign * sin_q3_abs, cos_q3)
                q2 = math.atan2(r4, z4) - math.atan2(
                    self.l3 * math.sin(q3),
                    self.l2 + self.l3 * math.cos(q3),
                )
                q4 = self.wrap_angle(alpha4 - (q2 + q3))
                q5 = self.wrap_angle(phi - alpha4)
                q6 = self.joint6_value

                q_cand = [q1, self.wrap_angle(q2), self.wrap_angle(q3), q4, q5, q6]
                if not self.check_limits(q_cand):
                    continue

                fk_pos = self.fk_position(q_cand)
                fk_err = float(np.linalg.norm(fk_pos - np.array([x, y, z], dtype=float)))
                if fk_err <= self.fk_error_tolerance:
                    solutions.append((q_cand, fk_err))

        return solutions

    def solve_ik(
        self,
        x: float,
        y: float,
        z: float,
    ) -> Optional[Tuple[List[float], float, float]]:
        curr = self.current_joints or [0.0] * 6
        candidates = []

        pitch = self.pitch_min_deg
        while pitch <= self.pitch_max_deg + 1.0e-9:
            for q_cand, fk_err in self.solve_for_pitch(x, y, z, pitch):
                pitch_cost = abs(pitch - self.preferred_pitch_deg)
                # Penalize elbow-down (q3 < 0) so the arm arches cleanly above the ground/rover
                elbow_penalty = 0.0 if q_cand[2] >= 0.0 else 5.0
                # Smooth load distribution across J2~J5 and minimal motion from current pose
                bend_cost = 0.3 * (q_cand[2] ** 2 + q_cand[3] ** 2 + q_cand[4] ** 2)
                move_cost = sum((c - p) ** 2 for c, p in zip(q_cand[:5], curr[:5]))

                total_cost = pitch_cost * 0.2 + elbow_penalty + bend_cost + move_cost
                candidates.append((total_cost, fk_err, q_cand, pitch))

            pitch += self.pitch_step_deg

        if not candidates:
            return None

        candidates.sort(key=lambda item: item[0])
        _, fk_err, best_q, best_pitch = candidates[0]
        return best_q, best_pitch, fk_err

    # ======================================================
    # Minimum-Jerk (Quintic Polynomial) Trajectory Execution
    # ======================================================
    def publish_joint_command(
        self,
        positions: List[float],
        velocities: Optional[List[float]] = None,
    ) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.JOINT_NAMES)
        msg.position = [float(p) for p in positions]
        if velocities is not None:
            msg.velocity = [float(v) for v in velocities]
        self.arm_cmd_pub.publish(msg)

    def execute_motion(self, q_target: List[float], duration: float) -> None:
        """
        Compute or dynamically replan a C^2-continuous 5th-order Quintic trajectory.
        If a trajectory is already running, inherits the instantaneous (q, v, a) state
        as initial boundary conditions so there is zero velocity/acceleration discontinuity.
        """
        with self.traj_lock:
            now = time.monotonic()

            if self.traj_active and self.traj_coeffs is not None:
                # Sample current running trajectory at exact switch time t_elapsed
                t_elapsed = min(self.traj_duration, max(0.0, now - self.traj_t0))
                q0, v0, a0 = self._eval_quintic(self.traj_coeffs, t_elapsed)
                is_replan = True
            else:
                q_init = self.current_joints if self.current_joints is not None else [0.0] * 6
                q0 = np.array(q_init, dtype=float)
                v0 = np.zeros(6, dtype=float)
                a0 = np.zeros(6, dtype=float)
                is_replan = False

            qf = np.array(q_target, dtype=float)
            vf = np.zeros(6, dtype=float)
            af = np.zeros(6, dtype=float)

            if not self.use_quintic_spline or duration <= 0.1:
                self.traj_active = False
                self.cmd_q = qf.copy()
                self.cmd_v = np.zeros(6, dtype=float)
                self.cmd_a = np.zeros(6, dtype=float)
                self.publish_joint_command(qf.tolist())
                self.calc_done_pub.publish(Bool(data=True))
                return

            delta_q = qf - q0
            max_delta_rad = float(np.max(np.abs(delta_q)))

            # If already at target and nearly stationary, finish immediately
            if max_delta_rad < 1.0e-4 and float(np.max(np.abs(v0))) < 1.0e-3:
                self.traj_active = False
                self.publish_joint_command(qf.tolist())
                self.calc_done_pub.publish(Bool(data=True))
                return

            # Adaptive duration scaling: ensures peak velocity stays within max_joint_vel_rad_s
            min_vel_duration = (1.875 * max_delta_rad) / self.max_joint_vel_rad_s
            effective_duration = max(0.25, max(float(duration), min_vel_duration) if not is_replan else max(0.5, min_vel_duration))

            self.traj_coeffs = self._solve_quintic_coeffs(q0, v0, a0, qf, vf, af, effective_duration)
            self.traj_t0 = now
            self.traj_duration = effective_duration
            self.traj_q_goal = qf.copy()
            self.traj_active = True

            mode_tag = 'REPLAN (C2 smooth)' if is_replan else 'NEW'
            self.get_logger().info(
                f'[{mode_tag}] Quintic trajectory: max_Δ={math.degrees(max_delta_rad):.1f}°, '
                f'|v0|_max={math.degrees(float(np.max(np.abs(v0)))):.1f}°/s, T={effective_duration:.2f}s'
            )

    @staticmethod
    def _solve_quintic_coeffs(
        q0: np.ndarray,
        v0: np.ndarray,
        a0: np.ndarray,
        qf: np.ndarray,
        vf: np.ndarray,
        af: np.ndarray,
        T: float,
    ) -> np.ndarray:
        """
        Closed-form 5th-order polynomial coefficients for arbitrary boundary conditions:
          q(t) = a0 + a1*t + a2*t^2 + a3*t^3 + a4*t^4 + a5*t^5,  t in [0, T]
        Returns array of shape (6, 6) where row i is [c0, c1, c2, c3, c4, c5].
        """
        T2 = T * T
        T3 = T2 * T
        T4 = T3 * T
        T5 = T4 * T

        h = qf - q0
        c0 = q0
        c1 = v0
        c2 = 0.5 * a0
        c3 = (20.0 * h - (8.0 * vf + 12.0 * v0) * T - (3.0 * a0 - af) * T2) / (2.0 * T3)
        c4 = (-30.0 * h + (14.0 * vf + 16.0 * v0) * T + (3.0 * a0 - 2.0 * af) * T2) / (2.0 * T4)
        c5 = (12.0 * h - 6.0 * (vf + v0) * T - (a0 - af) * T2) / (2.0 * T5)
        return np.stack([c0, c1, c2, c3, c4, c5], axis=1)

    @staticmethod
    def _eval_quintic(coeffs: np.ndarray, t: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Evaluate position q(t), velocity v(t), and acceleration a(t) at time t."""
        t2 = t * t
        t3 = t2 * t
        t4 = t3 * t
        t5 = t4 * t

        c0, c1, c2, c3, c4, c5 = (coeffs[:, i] for i in range(6))
        q = c0 + c1 * t + c2 * t2 + c3 * t3 + c4 * t4 + c5 * t5
        v = c1 + 2.0 * c2 * t + 3.0 * c3 * t2 + 4.0 * c4 * t3 + 5.0 * c5 * t4
        a = 2.0 * c2 + 6.0 * c3 * t + 12.0 * c4 * t2 + 20.0 * c5 * t3
        return q, v, a

    def _trajectory_timer_callback(self) -> None:
        """30Hz real-time trajectory streaming & completion check."""
        with self.traj_lock:
            if not self.traj_active or self.traj_coeffs is None or self.traj_q_goal is None:
                return

            elapsed = time.monotonic() - self.traj_t0
            if elapsed >= self.traj_duration:
                qf = self.traj_q_goal.copy()
                self.cmd_q = qf
                self.cmd_v = np.zeros(6, dtype=float)
                self.cmd_a = np.zeros(6, dtype=float)
                self.traj_active = False
                self.publish_joint_command(qf.tolist())
                self.calc_done_pub.publish(Bool(data=True))
                return

            q_step, v_step, a_step = self._eval_quintic(self.traj_coeffs, elapsed)
            self.cmd_q = q_step
            self.cmd_v = v_step
            self.cmd_a = a_step
            self.publish_joint_command(q_step.tolist(), velocities=np.abs(v_step).tolist())


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SixDofIkController()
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
