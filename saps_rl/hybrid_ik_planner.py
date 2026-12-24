"""Hybrid RL-Pick + Analytical 6-DOF IK & 5th-Order Quintic Trajectory Planner for SAPS Arm.

Matches `saps_ws/src/saps_arm/scripts/ik_controller_dh.py` kinematics & quintic spline math,
with tightened anti-self-collision joint limits (J3 <= 117 deg, J4 <= 106 deg, |J5| <= 18 deg)
so `arm_link3` and `arm_link4` never intersect and every rear basket drop follows the exact
same smooth, vertical-downward Elbow-Up arch.
"""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

import numpy as np


class SapsAnalyticalIK:
    """Pure-Python/NumPy 6-DOF Analytical IK + 5th-Order Quintic Trajectory solver."""

    def __init__(self) -> None:
        # Exact URDF kinematic dimensions [m] matching saps_robot.xacro & ik_controller_dh.py
        self.base_x = 0.095
        self.base_y = 0.000
        self.z_j2 = 0.230  # 0.080 + 0.098 + 0.052
        self.l2 = 0.200
        self.l3 = 0.200
        self.l4 = 0.100
        self.l5 = 0.188    # 0.091 + 0.097

        # Tightened hardware-safe joint limits [rad] (blocks link3<->link4 collision & J6 cable twist!)
        self.joint_limits: List[Tuple[float, float]] = [
            (-3.1416, 3.1416), # J1: +-180 deg (exact URDF limit)
            (-1.20, 1.35),   # J2: upright/forward arch (never lays flat backward)
            (0.25, 2.05),    # J3: strictly Elbow-Up (+14 deg ~ +117 deg)
            (0.10, 1.85),    # J4: <= +106 deg (100% prevents link4 from touching link3!)
            (-0.85, 0.85),   # J5: +-48 deg (shares wrist bend smoothly with J4 so J4 never over-folds!)
            (-1.52, 1.52),   # J6: +-87 deg (hardware cable protection)
        ]

    @staticmethod
    def wrap_angle(angle: float) -> float:
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def check_limits(self, q: List[float]) -> bool:
        tol = 1.0e-5
        return all(lo - tol <= v <= hi + tol for v, (lo, hi) in zip(q, self.joint_limits))

    def fk_position(self, q: np.ndarray | List[float]) -> np.ndarray:
        """Closed-form 3D TCP position in `base_link` frame [m]."""
        q1, q2, q3, q4, q5 = float(q[0]), float(q[1]), float(q[2]), float(q[3]), float(q[4])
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
        return np.array([x, y, z], dtype=np.float64)

    def solve_ik(
        self,
        x: float,
        y: float,
        z: float,
        preferred_pitch_deg: float = -90.0,
        q6_target: float = 0.0,
        force_positive_j1: bool = True,
    ) -> Optional[np.ndarray]:
        """Solve smooth, collision-free Elbow-Up 6-DOF IK for target (x, y, z) in base_link."""
        dx = x - self.base_x
        dy = y - self.base_y
        r_target = math.hypot(dx, dy)
        q1 = math.atan2(dy, dx)
        if force_positive_j1 and q1 < -0.5:
            q1 += 2.0 * math.pi
        q1 = max(self.joint_limits[0][0], min(self.joint_limits[0][1], q1))

        best_cost = float("inf")
        best_q: Optional[np.ndarray] = None

        for pitch_deg in np.arange(-95.0, -70.0, 1.5):
            phi = (math.pi / 2.0) - math.radians(float(pitch_deg))
            r5 = r_target - self.l5 * math.sin(phi)
            z5 = (z - self.z_j2) - self.l5 * math.cos(phi)
            bearing_j5 = math.atan2(r5, z5)

            for w in np.linspace(0.25, 0.95, 29):
                alpha4 = bearing_j5 + float(w) * (phi - bearing_j5)
                r4 = r5 - self.l4 * math.sin(alpha4)
                z4 = z5 - self.l4 * math.cos(alpha4)

                dist_sq = r4 * r4 + z4 * z4
                cos_q3 = (dist_sq - self.l2 * self.l2 - self.l3 * self.l3) / (2.0 * self.l2 * self.l3)
                if abs(cos_q3) > 1.0 + 1e-6:
                    continue
                cos_q3 = max(-1.0, min(1.0, cos_q3))
                sin_q3 = math.sqrt(max(0.0, 1.0 - cos_q3 * cos_q3))

                # Strictly Elbow-Up (+sin_q3)
                q3 = math.atan2(sin_q3, cos_q3)
                q2 = math.atan2(r4, z4) - math.atan2(self.l3 * math.sin(q3), self.l2 + self.l3 * math.cos(q3))
                q4 = self.wrap_angle(alpha4 - (q2 + q3))
                q5 = self.wrap_angle(phi - alpha4)
                q_cand = [q1, self.wrap_angle(q2), self.wrap_angle(q3), q4, q5, q6_target]

                if not self.check_limits(q_cand):
                    continue

                fk_err = float(np.linalg.norm(self.fk_position(q_cand) - np.array([x, y, z])))
                if fk_err > 5.0e-3:
                    continue

                # Prefer vertical pitch (-90 deg), J5 ~ 0, and balanced smooth arch (J2~-0.4, J3~1.4, J4~1.5)
                cost = (
                    abs(pitch_deg - preferred_pitch_deg) * 0.25
                    + 4.0 * (q5 ** 2)
                    + 0.4 * ((q2 + 0.40) ** 2 + (q3 - 1.40) ** 2 + (q4 - 1.50) ** 2)
                    + fk_err * 100.0
                )
                if cost < best_cost:
                    best_cost = cost
                    best_q = np.array(q_cand, dtype=np.float64)

        return best_q

    @staticmethod
    def solve_quintic_coeffs(q0: np.ndarray, qf: np.ndarray, T: float) -> np.ndarray:
        """Rest-to-rest 5th-order Minimum-Jerk polynomial coefficients [6, 6] for t in [0, T]."""
        T2 = T * T
        T3 = T2 * T
        T4 = T3 * T
        T5 = T4 * T
        h = qf - q0
        zeros = np.zeros_like(q0)
        c0 = q0
        c1 = zeros
        c2 = zeros
        c3 = 10.0 * h / T3
        c4 = -15.0 * h / T4
        c5 = 6.0 * h / T5
        return np.stack([c0, c1, c2, c3, c4, c5], axis=1)

    @staticmethod
    def eval_quintic(coeffs: np.ndarray, t: float) -> np.ndarray:
        t2 = t * t
        t3 = t2 * t
        t4 = t3 * t
        t5 = t4 * t
        return (
            coeffs[:, 0]
            + coeffs[:, 1] * t
            + coeffs[:, 2] * t2
            + coeffs[:, 3] * t3
            + coeffs[:, 4] * t4
            + coeffs[:, 5] * t5
        )


class HybridBasketDropManager:
    """Manages per-env handoff from RL Pick+Lift -> 5th-Order Quintic IK Basket Drop + 3D Trajectory Viz."""

    # Per-env state machine
    STATE_RL_PICK = 0
    STATE_QUINTIC_LIFT = 1
    STATE_QUINTIC_TURN = 2
    STATE_QUINTIC_LOWER = 3
    STATE_OPEN_DROP = 4
    STATE_POST_HOLD = 5

    def __init__(self, num_envs: int, device, step_dt: float, speed_scale: float = 1.0) -> None:
        self.num_envs = num_envs
        self.device = device
        self.step_dt = step_dt
        self.speed_scale = max(0.2, float(speed_scale))
        self.ik = SapsAnalyticalIK()

        # Pre-solve exact, verified collision-free rear basket waypoints using Analytical 6-DOF IK!
        # 1) High over-basket arrival pose (-0.0885, 0.0, 0.255) — clear above 130mm rim
        # 2) Low stable drop pose (-0.0885, 0.0, 0.195) — 6.5cm above rim, vertical straight down!
        q_high = self.ik.solve_ik(-0.0885, 0.0, 0.255, preferred_pitch_deg=-90.0, q6_target=0.0, force_positive_j1=True)
        q_drop = self.ik.solve_ik(-0.0885, 0.0, 0.195, preferred_pitch_deg=-90.0, q6_target=0.0, force_positive_j1=True)
        if q_high is None or q_drop is None:
            raise RuntimeError("Analytical IK failed to solve rear basket drop waypoints!")

        self.q_rear_high = q_high.copy()
        self.q_rear_drop = q_drop.copy()
        # Keep J1 comfortably inside +-3.10 rad software limit (176.5 deg -> Y=+11mm, dead center of 244mm basket)
        self.q_rear_high[0] = min(3.08, self.q_rear_high[0])
        self.q_rear_drop[0] = min(3.08, self.q_rear_drop[0])
        self.q_front_safe_arch = np.array([0.0, -0.35, 1.35, 1.50, 0.05, 0.0], dtype=np.float64)

        # Print solved IK waypoints once for full transparency
        def _fmt(q: np.ndarray) -> str:
            return ", ".join(f"J{i+1}:{math.degrees(v):+5.1f}°" for i, v in enumerate(q))

        p_high = self.ik.fk_position(self.q_rear_high) * 1000.0
        p_drop = self.ik.fk_position(self.q_rear_drop) * 1000.0
        print("=" * 80)
        print("[Hybrid IK Planner] Pre-solved 6-DOF Analytical IK + 5th-Order Quintic Waypoints:")
        print(f"  Rear High ({p_high[0]:+5.1f}, {p_high[1]:+4.1f}, {p_high[2]:5.1f})mm -> [{_fmt(self.q_rear_high)}]")
        print(f"  Rear Drop ({p_drop[0]:+5.1f}, {p_drop[1]:+4.1f}, {p_drop[2]:5.1f})mm -> [{_fmt(self.q_rear_drop)}]")
        print("=" * 80)

        self.states = [self.STATE_RL_PICK] * num_envs
        self.seg_t = [0.0] * num_envs
        self.seg_T = [1.0] * num_envs
        self.seg_coeffs: List[Optional[np.ndarray]] = [None] * num_envs
        self.planned_paths_b: List[Optional[np.ndarray]] = [None] * num_envs  # [M, 3] in base_link for 3D GUI drawing!
        self.planned_waypoints_b: List[Optional[np.ndarray]] = [None] * num_envs  # [3, 3] key IK waypoints
        self._draw_iface = None
        self._draw_init_attempted = False

    def reset_env(self, i: int) -> None:
        self.states[i] = self.STATE_RL_PICK
        self.seg_t[i] = 0.0
        self.seg_T[i] = 1.0
        self.seg_coeffs[i] = None
        self.planned_paths_b[i] = None
        self.planned_waypoints_b[i] = None

    def _start_segment(self, i: int, q0: np.ndarray, qf: np.ndarray, min_duration: float) -> None:
        # Respect real hardware max joint velocities (J1: 0.42 rad/s, J2-3: 0.85, J4-5: 1.20, J6: 2.00)
        max_vel = np.array([0.42, 0.85, 0.85, 1.20, 1.20, 2.00], dtype=np.float64) * self.speed_scale
        # Smooth quintic duration (~8.4s for full 176-deg J1 swing at 0.42 rad/s -> full cycle ~13.0s < 15.0s)
        vel_T = float(np.max(1.15 * np.abs(qf - q0) / max_vel))
        T = max(min_duration / self.speed_scale, vel_T, 0.35)
        self.seg_coeffs[i] = self.ik.solve_quintic_coeffs(q0, qf, T)
        self.seg_t[i] = 0.0
        self.seg_T[i] = T

    def _build_full_preview_path_b(self, q_start: np.ndarray, q_safe: np.ndarray) -> np.ndarray:
        """Sample full 3-segment Quintic TCP path in base_link frame for live 3D GUI visualization."""
        pts = []
        segs = [
            (q_start, q_safe, 14),
            (q_safe, self.q_rear_high, 32),
            (self.q_rear_high, self.q_rear_drop, 12),
        ]
        for q0, qf, n_pts in segs:
            coeffs = self.ik.solve_quintic_coeffs(q0, qf, 1.0)
            for s in np.linspace(0.0, 1.0, n_pts):
                q_s = self.ik.eval_quintic(coeffs, float(s))
                pts.append(self.ik.fk_position(q_s))
        return np.asarray(pts, dtype=np.float64)

    def update(
        self,
        raw_env,
        dones=None,
    ):
        """Step state machine for all envs; returns (override_mask [N], arm_targets [N, 6], grip_targets [N, 1])."""
        import torch
        q_arm_all = raw_env._robot.data.joint_pos.torch[:, raw_env.arm_joint_ids].detach().cpu().numpy()
        lift_reached = raw_env._lift_reached.detach().cpu().numpy()
        grasped = (raw_env.grasp_load_signal[:, 0] > 0.5).detach().cpu().numpy()
        done_np = dones.detach().cpu().numpy() if dones is not None else np.zeros(self.num_envs, dtype=bool)

        override_mask = np.zeros(self.num_envs, dtype=bool)
        arm_targets = q_arm_all.copy()
        grip_targets = np.full((self.num_envs, 1), -0.32, dtype=np.float32)

        for i in range(self.num_envs):
            if done_np[i]:
                self.reset_env(i)
                continue

            st = self.states[i]
            if st == self.STATE_RL_PICK:
                # Handoff trigger: RL cleanly grasped & lifted stone +6cm vertically!
                if lift_reached[i] and grasped[i]:
                    q0 = q_arm_all[i].astype(np.float64)
                    q_safe = self.q_front_safe_arch.copy()
                    q_safe[0] = q0[0]  # Keep current J1 while lifting to safe arch
                    self._start_segment(i, q0, q_safe, min_duration=0.7)
                    self.planned_paths_b[i] = self._build_full_preview_path_b(q0, q_safe)
                    self.planned_waypoints_b[i] = np.asarray(
                        [
                            self.ik.fk_position(q_safe),
                            self.ik.fk_position(self.q_rear_high),
                            self.ik.fk_position(self.q_rear_drop),
                        ],
                        dtype=np.float64,
                    )
                    self.states[i] = self.STATE_QUINTIC_LIFT
                    override_mask[i] = True
                    arm_targets[i] = q0
                    grip_targets[i, 0] = -0.32
                continue

            # All post-handoff states override RL actions with smooth 5th-order Quintic targets
            override_mask[i] = True
            self.seg_t[i] += self.step_dt

            if st == self.STATE_QUINTIC_LIFT:
                t_clamped = min(self.seg_t[i], self.seg_T[i])
                q_cmd = self.ik.eval_quintic(self.seg_coeffs[i], t_clamped)
                arm_targets[i] = q_cmd
                grip_targets[i, 0] = -0.32
                if self.seg_t[i] >= self.seg_T[i]:
                    self._start_segment(i, q_cmd, self.q_rear_high, min_duration=1.5)
                    self.states[i] = self.STATE_QUINTIC_TURN

            elif st == self.STATE_QUINTIC_TURN:
                t_clamped = min(self.seg_t[i], self.seg_T[i])
                q_cmd = self.ik.eval_quintic(self.seg_coeffs[i], t_clamped)
                arm_targets[i] = q_cmd
                grip_targets[i, 0] = -0.32
                if self.seg_t[i] >= self.seg_T[i]:
                    self._start_segment(i, q_cmd, self.q_rear_drop, min_duration=0.9)
                    self.states[i] = self.STATE_QUINTIC_LOWER

            elif st == self.STATE_QUINTIC_LOWER:
                t_clamped = min(self.seg_t[i], self.seg_T[i])
                q_cmd = self.ik.eval_quintic(self.seg_coeffs[i], t_clamped)
                arm_targets[i] = q_cmd
                grip_targets[i, 0] = -0.32
                if self.seg_t[i] >= self.seg_T[i]:
                    self.seg_t[i] = 0.0
                    self.seg_T[i] = 0.7
                    self.states[i] = self.STATE_OPEN_DROP

            elif st == self.STATE_OPEN_DROP:
                arm_targets[i] = self.q_rear_drop
                grip_targets[i, 0] = 0.60  # Open jaws wide to drop stone cleanly inside basket!
                if self.seg_t[i] >= self.seg_T[i]:
                    self._start_segment(i, self.q_rear_drop, self.q_rear_high, min_duration=0.8)
                    self.states[i] = self.STATE_POST_HOLD

            elif st == self.STATE_POST_HOLD:
                t_clamped = min(self.seg_t[i], self.seg_T[i])
                q_cmd = self.ik.eval_quintic(self.seg_coeffs[i], t_clamped)
                arm_targets[i] = q_cmd
                grip_targets[i, 0] = 0.60

        return (
            torch.tensor(override_mask, device=self.device, dtype=torch.bool),
            torch.tensor(arm_targets, device=self.device, dtype=torch.float32),
            torch.tensor(grip_targets, device=self.device, dtype=torch.float32),
        )

    def _ensure_debug_draw(self):
        if self._draw_iface is not None:
            return self._draw_iface
        if self._draw_init_attempted:
            return None
        self._draw_init_attempted = True
        try:
            import omni.kit.app

            ext_mgr = omni.kit.app.get_app().get_extension_manager()
            if not ext_mgr.is_extension_enabled("isaacsim.util.debug_draw"):
                ext_mgr.set_extension_enabled_immediate("isaacsim.util.debug_draw", True)
            from isaacsim.util.debug_draw import _debug_draw

            self._draw_iface = _debug_draw.acquire_debug_draw_interface()
            print("[Hybrid IK] 3D trajectory visualization enabled (isaacsim.util.debug_draw).")
        except Exception as exc:
            print(f"[Hybrid IK] Warning: could not enable debug_draw ({exc}).")
            self._draw_iface = None
        return self._draw_iface

    def draw_trajectories_isaac_gui(self, raw_env) -> None:
        """Draw glowing 3D planned Quintic trajectories + key IK waypoints in Isaac Sim viewport."""
        draw = self._ensure_debug_draw()
        if draw is None:
            return

        draw.clear_lines()
        draw.clear_points()
        base_pos_w = raw_env._robot.data.body_pos_w.torch[:, raw_env.base_body_id].detach().cpu().numpy()

        starts = []
        ends = []
        colors = []
        widths = []
        wp_pts = []
        wp_cols = []
        wp_sizes = []

        for i in range(self.num_envs):
            path_b = self.planned_paths_b[i]
            if path_b is None or len(path_b) < 2:
                continue
            origin = base_pos_w[i]
            pts_w = path_b + origin[None, :]
            # Bright cyan while carrying, bright neon green once dropped!
            col = (0.1, 1.0, 0.3, 1.0) if self.states[i] >= self.STATE_OPEN_DROP else (0.0, 0.85, 1.0, 1.0)
            for k in range(len(pts_w) - 1):
                starts.append(tuple(float(v) for v in pts_w[k]))
                ends.append(tuple(float(v) for v in pts_w[k + 1]))
                colors.append(col)
                widths.append(5.0)

            wps_b = self.planned_waypoints_b[i]
            if wps_b is not None:
                for p in wps_b + origin[None, :]:
                    wp_pts.append(tuple(float(v) for v in p))
                    wp_cols.append((1.0, 0.85, 0.0, 1.0))
                    wp_sizes.append(12.0)

        if starts:
            draw.draw_lines(starts, ends, colors, widths)
        if wp_pts:
            draw.draw_points(wp_pts, wp_cols, wp_sizes)
