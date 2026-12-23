"""Direct-workflow RL Environment for SAPS 6-DOF Arm Autonomous Grasping with 4-Stage Overhead-to-Vertical Grasp, 12 Diverse Stones, 8x8 ToF, and Safety Guards."""

from __future__ import annotations

from collections.abc import Sequence
import json
import math
import torch

from isaaclab_physx.sim.schemas import PhysxRigidBodyCfg

import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation, ArticulationCfg, AssetBaseCfg, RigidObject, RigidObjectCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensor, ContactSensorCfg
from isaaclab.sim import SimulationCfg
from isaaclab.sim.utils.stage import get_current_stage
from isaaclab.utils import configclass, index_fill_
from isaaclab.utils.math import matrix_from_quat, quat_apply, quat_apply_inverse, quat_from_euler_xyz

from .saps_robot_cfg import (
    ARM_JOINT_NAMES,
    ARM_MAX_VEL_RAD_S,
    ASSETS_DIR,
    GRIPPER_JOINT_MULTIPLIERS,
    GRIPPER_URDF_CLOSE_RAD,
    GRIPPER_URDF_OPEN_RAD,
    REAL_HOME_POSE_RAD,
    SAPS_ROBOT_CFG,
    expand_gripper_mimic_targets,
)

STONES_DIR = ASSETS_DIR / "stones"
STONE_USD_PATHS = [str(p) for p in sorted(STONES_DIR.glob("stone_*.usda"))]
if not STONE_USD_PATHS:
    raise FileNotFoundError(f"No stone_*.usda assets found in {STONES_DIR}. Run generate_stone_assets.py first.")

# Half-length of the 38mm silicone pad along local +Z -> exact fingertip is +0.019m from pad center!
PAD_TIP_LOCAL_OFFSET = (0.0, 0.0, 0.019)


@configclass
class SapsArmGraspSceneCfg(InteractiveSceneCfg):
    """Scene configuration for SAPS stationary rover + 6-DOF arm + 12 heterogeneous stones + filtered pad contact sensors."""

    ground: AssetBaseCfg = AssetBaseCfg(
        prim_path="/World/GroundPlane",
        spawn=sim_utils.GroundPlaneCfg(),
    )
    light: AssetBaseCfg = AssetBaseCfg(
        prim_path="/World/DomeLight",
        spawn=sim_utils.DomeLightCfg(intensity=2500.0, color=(0.85, 0.85, 0.85)),
    )
    robot: ArticulationCfg = SAPS_ROBOT_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

    stone: RigidObjectCfg = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Stone",
        spawn=sim_utils.MultiUsdFileCfg(
            usd_path=STONE_USD_PATHS,
            rigid_props=PhysxRigidBodyCfg(
                solver_position_iteration_count=16,
                solver_velocity_iteration_count=2,
                disable_gravity=False,
                max_depenetration_velocity=5.0,
            ),
            activate_contact_sensors=True,
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.38, 0.0, 0.020)),
    )

    # Filtered strictly against {ENV_REGEX_NS}/Stone so floor touches are NEVER mistaken for stone grasping!
    left_pad_contact: ContactSensorCfg = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Robot/Geometry/.*/gripper_left_pad_link",
        update_period=0.0,
        history_length=1,
        filter_prim_paths_expr=["{ENV_REGEX_NS}/Stone"],
    )
    right_pad_contact: ContactSensorCfg = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Robot/Geometry/.*/gripper_right_pad_link",
        update_period=0.0,
        history_length=1,
        filter_prim_paths_expr=["{ENV_REGEX_NS}/Stone"],
    )


@configclass
class SapsArmGraspEnvCfg(DirectRLEnvCfg):
    """Configuration for SAPS 6-DOF Joint-Space RL Grasping Environment (30Hz control, 88D obs, 7D act)."""

    # 120Hz physics / decimation 4 = exact 30.0Hz policy control (matches mks_can_bridge_node poll_rate_hz=30.0)
    decimation: int = 4
    episode_length_s: float = 7.0
    action_space: int = 7
    observation_space: int = 88
    state_space: int = 0

    sim: SimulationCfg = SimulationCfg(dt=1.0 / 120.0, render_interval=decimation)
    scene: SapsArmGraspSceneCfg = SapsArmGraspSceneCfg(num_envs=1024, env_spacing=1.5)

    # Spawn range in base_link XY [m] (absorbs +-6cm Nav2 stopping tolerances around 36cm front target, comfortably inside 90-deg vertical lift envelope)
    stone_x_range: tuple[float, float] = (0.30, 0.42)
    stone_y_range: tuple[float, float] = (-0.10, 0.10)

    # Domain Randomization parameters
    d455_bias_xy_max: float = 0.020   # +-2.0cm D455 camera calibration / depth bias
    d455_bias_z_max: float = 0.010    # +-1.0cm D455 Z bias
    d455_jitter_std: float = 0.002    # 2mm frame-to-frame YOLO/depth jitter
    tof_min_range: float = 0.010      # 10mm min VL53L8CX range
    tof_max_range: float = 0.400      # 400mm clipped local range
    tof_noise_std: float = 0.005      # 5mm Gaussian ToF ranging noise
    tof_dropout_prob: float = 0.03    # 3% invalid zone dropout -> max_range (0.40m)

    # Calm, smooth joint velocity scaling & EMA anti-chattering filter (matching ~35-40 deg/s real arm speed)
    arm_action_vel_scale: float = 0.48
    ema_alpha: float = 0.55
    pad_grasp_force_threshold_n: float = 0.50

    # Overhead-Approach -> Narrow-Axis ToF Scan -> Deep Insertion -> Grasp -> Vertical-Lift Geometry
    hover_offset_z_m: float = 0.060        # Hover +6.0cm above stone so 8x8 ToF (~9.8mm/px) clearly resolves narrow axis!
    min_safe_pad_center_z_m: float = 0.0205 # Places fingertip (center - 19mm) ~1.5mm above floor so small pebbles sit deep inside pads!
    floor_gentle_force_tol_n: float = 3.0   # Allow gentle <3.0N slow grazing on floor; heavily penalize hard slams!
    lift_target_z_m: float = 0.125         # Target jaw height during Stage 4 vertical lift
    lift_success_delta_z_m: float = 0.060  # Stone lifted +6.0cm above its resting center height

    # 4-Stage Positive Reward weights (strictly monotonic Stage 1 -> 2 -> 3 -> 4!)
    rew_waypoint_reach_scale: float = 2.5  # Follows Overhead Hover -> Deep Vertical Descent waypoint
    rew_fine_descent_scale: float = 3.5    # Precision XY + Deep-Z insertion inside vertical column
    rew_orient_scale: float = 3.0          # Strong top-down + narrow-axis wrist roll (J6) alignment via 8x8 ToF
    rew_close_jaws_scale: float = 4.0      # Closes jaws ONLY after ToF confirms stone is deep inside open pads!
    rew_pinch_grasp_scale: float = 5.5     # Scaled by deep_pinch_factor (penalizes shallow tip-pinching!)
    rew_lift_dense_scale: float = 24.0     # Strong conflict-free vertical height + velocity pull once deeply pinched
    rew_lift_success_bonus: float = 20.0   # Holding stone >= +6cm vertically in the air

    # Safety, Posture & Smoothness Penalty weights
    pen_low_approach_scale: float = -2.5   # Prevents diagonal diving before XY is aligned overhead!
    pen_stone_drag_scale: float = -10.0    # Blocks excavator floor-dragging / horizontal pulling at ALL heights!
    pen_premature_close_scale: float = -0.8 # Keeps jaws open above stone roof without freezing jaw exploration!
    pen_action_rate_scale: float = -0.05
    pen_joint_vel_scale: float = -0.006
    pen_floor_collision_scale: float = -6.0
    pen_awkward_posture_scale: float = -1.5
    pen_joint_limits_scale: float = -2.0
    pen_self_collision_scale: float = -6.0


class SapsArmGraspEnv(DirectRLEnv):
    """Direct RL environment for SAPS 6-DOF Arm Autonomous Grasping."""

    cfg: SapsArmGraspEnvCfg

    def __init__(self, cfg: SapsArmGraspEnvCfg, render_mode: str | None = None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)

        self._robot: Articulation = self.scene["robot"]
        self._stone: RigidObject = self.scene["stone"]
        self._left_pad_sensor: ContactSensor = self.scene["left_pad_contact"]
        self._right_pad_sensor: ContactSensor = self.scene["right_pad_contact"]

        self.arm_joint_ids, _ = self._robot.find_joints(ARM_JOINT_NAMES, preserve_order=True)
        self.grip_joint_ids, _ = self._robot.find_joints(list(GRIPPER_JOINT_MULTIPLIERS.keys()), preserve_order=True)
        self.main_grip_joint_id = self._robot.find_joints(["gripper_left_joint"])[0][0]

        self.base_body_id = self._robot.find_bodies("base_link")[0][0]
        self.arm_base_body_id = self._robot.find_bodies("arm_base_link")[0][0]
        self.link1_body_id = self._robot.find_bodies("arm_link1")[0][0]
        self.link2_body_id = self._robot.find_bodies("arm_link2")[0][0]
        self.link3_body_id = self._robot.find_bodies("arm_link3")[0][0]
        self.link4_body_id = self._robot.find_bodies("arm_link4")[0][0]
        self.link5_body_id = self._robot.find_bodies("arm_link5")[0][0]
        self.link6_body_id = self._robot.find_bodies("arm_link6")[0][0]
        self.tcp_body_id = self._robot.find_bodies("gripper_tcp_link")[0][0]
        self.tof_body_id = self._robot.find_bodies("tof_link")[0][0]
        self.left_pad_body_id = self._robot.find_bodies("gripper_left_pad_link")[0][0]
        self.right_pad_body_id = self._robot.find_bodies("gripper_right_pad_link")[0][0]

        self.distal_check_body_ids = [
            self.link4_body_id,
            self.link5_body_id,
            self.link6_body_id,
            self.tcp_body_id,
            self.left_pad_body_id,
            self.right_pad_body_id,
        ]
        self.wrist_check_body_ids = [
            self.link5_body_id,
            self.link6_body_id,
            self.tcp_body_id,
            self.left_pad_body_id,
            self.right_pad_body_id,
        ]

        soft_limits = self._robot.data.soft_joint_pos_limits.torch[0, self.arm_joint_ids]
        self.arm_pos_low = soft_limits[:, 0].clone()
        self.arm_pos_high = soft_limits[:, 1].clone()
        # Strict [-90 deg, +90 deg] hardware cable protection on joint6 (clamped at +-87.5 deg = +-1.527 rad)
        self.arm_pos_low[5] = max(float(self.arm_pos_low[5]), -math.pi * 0.5 + 0.043)
        self.arm_pos_high[5] = min(float(self.arm_pos_high[5]), math.pi * 0.5 - 0.043)
        self.home_arm_q = torch.tensor(REAL_HOME_POSE_RAD, device=self.device, dtype=torch.float32)
        max_vel = torch.tensor(ARM_MAX_VEL_RAD_S, device=self.device, dtype=torch.float32)
        self.max_arm_delta = max_vel * self.step_dt * self.cfg.arm_action_vel_scale
        self.runtime_speed_scale: float = 1.0

        self.pad_tip_offset_vec = torch.tensor(PAD_TIP_LOCAL_OFFSET, device=self.device, dtype=torch.float32).unsqueeze(0).expand(self.num_envs, -1)
        self.tof_dirs_local = self._build_vl53l8cx_rays()
        self.stone_half_extents = self._read_per_env_stone_half_extents()

        # Buffers
        self.actions = torch.zeros((self.num_envs, self.cfg.action_space), device=self.device)
        self.previous_actions = torch.zeros((self.num_envs, self.cfg.action_space), device=self.device)
        self.smoothed_actions = torch.zeros((self.num_envs, self.cfg.action_space), device=self.device)
        self.arm_targets = self._robot.data.default_joint_pos.torch[:, self.arm_joint_ids].clone()
        self.grip_target_1d = torch.full((self.num_envs, 1), GRIPPER_URDF_OPEN_RAD, device=self.device)

        self.stone_init_xy_w = torch.zeros((self.num_envs, 2), device=self.device)
        self.d455_episode_bias = torch.zeros((self.num_envs, 3), device=self.device)
        self.grasp_load_signal = torch.zeros((self.num_envs, 1), device=self.device)
        self.self_collision_violation = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._episode_succeeded = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._best_stone_lift = torch.zeros(self.num_envs, device=self.device)

        self._episode_reward_sums = {
            k: torch.zeros(self.num_envs, device=self.device)
            for k in (
                "waypoint_reach",
                "fine_descent",
                "orient",
                "close_jaws",
                "pinch_grasp",
                "lift_dense",
                "lift_bonus",
                "low_approach",
                "stone_drag",
                "premature_close",
                "action_rate",
                "joint_vel",
                "floor_collision",
                "awkward_posture",
                "joint_limits",
                "self_collision",
            )
        }

    def _read_per_env_stone_half_extents(self) -> torch.Tensor:
        """Read exact half-extents [N, 3] of whichever stone variant was spawned in each env_i."""
        meta_path = STONES_DIR / "stones_metadata.json"
        fallback_list = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else []

        stage = get_current_stage()
        extents = []
        for i in range(self.num_envs):
            size_xyz = None
            if stage is not None:
                prim = stage.GetPrimAtPath(f"/World/envs/env_{i}/Stone")
                if prim.IsValid():
                    cd = prim.GetCustomDataByKey("saps_size_xyz")
                    if cd is not None and len(cd) == 3:
                        size_xyz = (float(cd[0]), float(cd[1]), float(cd[2]))
            if size_xyz is None:
                if fallback_list:
                    s = fallback_list[i % len(fallback_list)]["size_xyz"]
                    size_xyz = (float(s[0]), float(s[1]), float(s[2]))
                else:
                    size_xyz = (0.028, 0.045, 0.028)
            extents.append([size_xyz[0] * 0.5, size_xyz[1] * 0.5, size_xyz[2] * 0.5])
        return torch.tensor(extents, device=self.device, dtype=torch.float32)

    def _setup_scene(self) -> None:
        super()._setup_scene()
        self._bind_silicone_pad_material()

    def _bind_silicone_pad_material(self) -> None:
        """Bind high-friction molded silicone physics material (mu_s=1.35, mu_d=1.15, e=0.0) to jaw pads before sim start."""
        from pxr import PhysxSchema, Sdf, UsdPhysics, UsdShade

        stage = get_current_stage()
        if stage is None:
            return
        mat_path = Sdf.Path("/World/Materials/SiliconePadPhysicsMaterial")
        shade_mat = UsdShade.Material.Define(stage, mat_path)
        phys_mat = UsdPhysics.MaterialAPI.Apply(shade_mat.GetPrim())
        phys_mat.CreateStaticFrictionAttr(1.35)
        phys_mat.CreateDynamicFrictionAttr(1.15)
        phys_mat.CreateRestitutionAttr(0.0)
        physx_mat = PhysxSchema.PhysxMaterialAPI.Apply(shade_mat.GetPrim())
        physx_mat.CreateFrictionCombineModeAttr("max")
        physx_mat.CreateRestitutionCombineModeAttr("min")

        for prim in stage.Traverse():
            if prim.GetName() in ("gripper_left_pad_link", "gripper_right_pad_link"):
                for child in prim.GetChildren():
                    if child.HasAPI(UsdPhysics.CollisionAPI):
                        binding_api = UsdShade.MaterialBindingAPI.Apply(child)
                        binding_api.Bind(shade_mat, UsdShade.Tokens.weakerThanDescendants, "physics")

    def _build_vl53l8cx_rays(self) -> torch.Tensor:
        """Build [64, 3] unit ray directions in tof_link matching vl53l8cx_node.py (45x45 deg FoV, row-major)."""
        angle_per_zone = math.radians(45.0 / 8.0)
        dirs = []
        for row in range(8):
            for col in range(8):
                theta_x = (col - 3.5) * angle_per_zone
                theta_y = (3.5 - row) * angle_per_zone
                vx = math.tan(theta_x)
                vy = -math.tan(theta_y)
                vz = 1.0
                norm = math.sqrt(vx * vx + vy * vy + vz * vz)
                dirs.append([vx / norm, vy / norm, vz / norm])
        return torch.tensor(dirs, device=self.device, dtype=torch.float32)

    def _compute_tof_8x8(self, noisy: bool = True) -> torch.Tensor:
        """Analytical GPU 8x8 raycast from tof_link against each env's specific stone OBB and Z=0 ground plane."""
        tof_pos_w = self._robot.data.body_pos_w.torch[:, self.tof_body_id]
        tof_quat_w = self._robot.data.body_quat_w.torch[:, self.tof_body_id]

        dirs_local = self.tof_dirs_local.unsqueeze(0).expand(self.num_envs, -1, -1)
        dirs_w = quat_apply(tof_quat_w.unsqueeze(1).expand(-1, 64, -1), dirs_local)
        orig_w = tof_pos_w.unsqueeze(1).expand(-1, 64, -1)

        max_r = self.cfg.tof_max_range
        dz = dirs_w[..., 2]
        t_ground = torch.where(dz < -1e-5, -orig_w[..., 2] / dz.clamp(max=-1e-5), torch.full_like(dz, max_r))
        t_ground = torch.where(t_ground > 0.0, t_ground, torch.full_like(t_ground, max_r))

        stone_pos_w = self._stone.data.root_pos_w.torch
        stone_quat_w = self._stone.data.root_quat_w.torch
        sq_exp = stone_quat_w.unsqueeze(1).expand(-1, 64, -1)

        ro_s = quat_apply_inverse(sq_exp, orig_w - stone_pos_w.unsqueeze(1))
        rd_s = quat_apply_inverse(sq_exp, dirs_w)

        inv_rd = 1.0 / torch.where(rd_s.abs() < 1e-6, torch.full_like(rd_s, 1e-6), rd_s)
        he = self.stone_half_extents.unsqueeze(1)
        t1 = (-he - ro_s) * inv_rd
        t2 = (he - ro_s) * inv_rd
        tmin = torch.minimum(t1, t2).amax(dim=-1)
        tmax = torch.maximum(t1, t2).amin(dim=-1)
        hit_stone = (tmax >= torch.clamp(tmin, min=0.0)) & (tmax > 0.0)
        t_stone = torch.where(hit_stone, torch.clamp(tmin, min=0.0), torch.full_like(tmin, max_r))

        dist = torch.minimum(t_ground, t_stone)
        if noisy:
            dist = dist + torch.randn_like(dist) * self.cfg.tof_noise_std
            dropout_mask = torch.rand_like(dist) < self.cfg.tof_dropout_prob
            dist = torch.where(dropout_mask, torch.full_like(dist, max_r), dist)
        return dist.clamp(self.cfg.tof_min_range, max_r)

    def _compute_self_and_rover_collision(self) -> tuple[torch.Tensor, torch.Tensor]:
        """Compute smooth safety-margin penalty [N] and hard collision flag [N] against own arm & rover/D455."""
        body_pos_w = self._robot.data.body_pos_w.torch
        base_pos_w = body_pos_w[:, self.base_body_id]
        base_quat_w = self._robot.data.body_quat_w.torch[:, self.base_body_id]

        distal_w = body_pos_w[:, self.distal_check_body_ids, :]
        k_distal = distal_w.shape[1]
        bq_exp = base_quat_w.unsqueeze(1).expand(-1, k_distal, -1)
        distal_b = quat_apply_inverse(bq_exp, distal_w - base_pos_w.unsqueeze(1))

        box_min = torch.tensor([-0.180, -0.145, -0.040], device=self.device).view(1, 1, 3)
        box_max = torch.tensor([0.190, 0.145, 0.145], device=self.device).view(1, 1, 3)
        outside_delta = torch.maximum(box_min - distal_b, distal_b - box_max).clamp(min=0.0)
        dist_to_rover = torch.linalg.norm(outside_delta, dim=-1).amin(dim=-1)

        rover_margin_pen = ((0.035 - dist_to_rover).clamp(min=0.0) / 0.035) ** 2
        rover_hit = dist_to_rover < 0.005

        wrist_w = body_pos_w[:, self.wrist_check_body_ids, :]
        p_arm_base = body_pos_w[:, self.arm_base_body_id]
        p_l1 = body_pos_w[:, self.link1_body_id]
        p_l2 = body_pos_w[:, self.link2_body_id]
        p_l3 = body_pos_w[:, self.link3_body_id]
        p_mid_upper = 0.5 * (p_l2 + p_l3)
        proximal_w = torch.stack([p_arm_base, p_l1, p_l2, p_mid_upper], dim=1)

        pw_diff = wrist_w.unsqueeze(2) - proximal_w.unsqueeze(1)
        min_self_dist = torch.linalg.norm(pw_diff, dim=-1).amin(dim=(1, 2))

        arm_self_pen = ((0.095 - min_self_dist).clamp(min=0.0) / 0.040).clamp(max=1.5) ** 2
        arm_self_hit = min_self_dist < 0.055

        hard_collision = rover_hit | arm_self_hit
        total_pen = rover_margin_pen + arm_self_pen + hard_collision.float() * 2.0
        return total_pen, hard_collision

    def _compute_posture_penalties(self, stone_pos_b: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Penalize awkward Elbow-Down / inverted wrist postures, excessive J1/J6 rotation, and joint limits."""
        arm_q = self._robot.data.joint_pos.torch[:, self.arm_joint_ids]
        q1, q2, q3, q4, q5, q6 = arm_q.unbind(dim=-1)

        pen_elbow_down = ((0.20 - q3).clamp(min=0.0) * 2.5) ** 2
        pen_wrist_invert = ((-0.25 - q4).clamp(min=0.0) * 2.0) ** 2 + ((-1.10 - q5).clamp(min=0.0) * 2.0) ** 2
        pen_shoulder_slam = ((q2 - 1.25).clamp(min=0.0) * 2.5) ** 2 + ((-0.95 - q2).clamp(min=0.0) * 2.5) ** 2

        desired_j1 = torch.atan2(stone_pos_b[:, 1], (stone_pos_b[:, 0] - 0.095).clamp(min=0.05))
        j1_err = (q1 - desired_j1).abs()
        pen_j1_overrot = (j1_err - 0.35).clamp(min=0.0) ** 2 * 3.0

        # Hardware cable protection: joint6 must stay strictly inside [-90 deg, +90 deg] around 0.0 rad!
        pen_j6_cable = ((q6.abs() - 1.38).clamp(min=0.0) / 0.19) ** 2 * 2.0

        awkward_total = pen_elbow_down + pen_wrist_invert + pen_shoulder_slam + pen_j1_overrot + pen_j6_cable

        margin = 0.08
        low_viol = ((self.arm_pos_low.unsqueeze(0) + margin) - arm_q).clamp(min=0.0)
        high_viol = (arm_q - (self.arm_pos_high.unsqueeze(0) - margin)).clamp(min=0.0)
        limit_pen = torch.sum((low_viol + high_viol) ** 2, dim=-1) * 10.0
        return awkward_total, limit_pen

    def _update_grasp_load_signal(self) -> None:
        """Compute binary stone-only grasp load indicator [N, 1] matching AX-18 Present Load + Stall."""
        # Filtered strictly against Stone prim (floor contacts excluded!)
        lf = torch.linalg.norm(self._left_pad_sensor.data.normal_force_matrix_w.torch[:, 0, 0, :], dim=-1)
        rf = torch.linalg.norm(self._right_pad_sensor.data.normal_force_matrix_w.torch[:, 0, 0, :], dim=-1)
        q_grip = self._robot.data.joint_pos.torch[:, self.main_grip_joint_id]
        cmd_grip = self.grip_target_1d.squeeze(-1)

        both_pads_pressing_stone = (lf > self.cfg.pad_grasp_force_threshold_n) & (rf > self.cfg.pad_grasp_force_threshold_n)
        # Motor target is commanding tighter than actual stalled jaw position (true AX-18 stall torque!)
        jaw_stalled_on_stone = (cmd_grip < q_grip - 0.02) & (q_grip > (GRIPPER_URDF_CLOSE_RAD + 0.02))
        self.grasp_load_signal[:, 0] = (both_pads_pressing_stone & jaw_stalled_on_stone).float()

    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        self.previous_actions[:] = self.actions
        self.actions[:] = actions.clamp(-1.0, 1.0)
        self.smoothed_actions[:] = (
            self.cfg.ema_alpha * self.actions + (1.0 - self.cfg.ema_alpha) * self.smoothed_actions
        )

        # Closed-loop stepper target integrator (matches real MKS 20:1/30:1 steppers; eliminates gravity lift deadzone!)
        cur_arm_q = self._robot.data.joint_pos.torch[:, self.arm_joint_ids]
        delta_q = self.smoothed_actions[:, :6] * self.max_arm_delta.unsqueeze(0) * self.runtime_speed_scale * 0.85
        integrated_targets = torch.clamp(self.arm_targets + delta_q, cur_arm_q - 0.045, cur_arm_q + 0.045)
        self.arm_targets[:] = torch.clamp(integrated_targets, self.arm_pos_low.unsqueeze(0), self.arm_pos_high.unsqueeze(0))

        norm_g = 0.5 * (self.smoothed_actions[:, 6:7] + 1.0)
        self.grip_target_1d[:] = GRIPPER_URDF_CLOSE_RAD + norm_g * (GRIPPER_URDF_OPEN_RAD - GRIPPER_URDF_CLOSE_RAD)

    def _apply_action(self) -> None:
        cmd = self._robot.actuators.target_command
        cmd.set_position_index(value=self.arm_targets, joint_ids=self.arm_joint_ids)
        # Drive ONLY gripper_left_joint; the 5 passive mimic joints stay strictly parallel via USD NewtonMimicAPI!
        cmd.set_position_index(value=self.grip_target_1d, joint_ids=[self.main_grip_joint_id])

    def _get_observations(self) -> dict[str, torch.Tensor]:
        self._update_grasp_load_signal()

        arm_pos = self._robot.data.joint_pos.torch[:, self.arm_joint_ids]
        arm_vel = self._robot.data.joint_vel.torch[:, self.arm_joint_ids]
        grip_pos = self._robot.data.joint_pos.torch[:, self.main_grip_joint_id : self.main_grip_joint_id + 1]

        base_pos_w = self._robot.data.body_pos_w.torch[:, self.base_body_id]
        base_quat_w = self._robot.data.body_quat_w.torch[:, self.base_body_id]
        stone_pos_w = self._stone.data.root_pos_w.torch
        stone_pos_b = quat_apply_inverse(base_quat_w, stone_pos_w - base_pos_w)
        noisy_stone_pos_b = (
            stone_pos_b
            + self.d455_episode_bias
            + torch.randn_like(stone_pos_b) * self.cfg.d455_jitter_std
        )

        tof_64 = self._compute_tof_8x8()

        obs = torch.cat(
            (
                arm_pos,                  # 6
                arm_vel,                  # 6
                grip_pos,                 # 1
                self.grasp_load_signal,   # 1
                noisy_stone_pos_b,        # 3
                tof_64,                   # 64
                self.previous_actions,    # 7
            ),
            dim=-1,
        )
        return {"policy": obs}

    def _get_rewards(self) -> torch.Tensor:
        self._update_grasp_load_signal()

        base_pos_w = self._robot.data.body_pos_w.torch[:, self.base_body_id]
        base_quat_w = self._robot.data.body_quat_w.torch[:, self.base_body_id]
        tcp_quat_w = self._robot.data.body_quat_w.torch[:, self.tcp_body_id]
        lpad_pos_w = self._robot.data.body_pos_w.torch[:, self.left_pad_body_id]
        rpad_pos_w = self._robot.data.body_pos_w.torch[:, self.right_pad_body_id]
        lpad_quat_w = self._robot.data.body_quat_w.torch[:, self.left_pad_body_id]
        rpad_quat_w = self._robot.data.body_quat_w.torch[:, self.right_pad_body_id]
        jaw_mid_w = 0.5 * (lpad_pos_w + rpad_pos_w)

        # Exact bottom-most fingertip coordinates (+19mm along pad +Z) for sub-mm floor guard!
        ltip_w = lpad_pos_w + quat_apply(lpad_quat_w, self.pad_tip_offset_vec)
        rtip_w = rpad_pos_w + quat_apply(rpad_quat_w, self.pad_tip_offset_vec)
        min_tip_z = torch.minimum(ltip_w[:, 2], rtip_w[:, 2])

        stone_pos_w = self._stone.data.root_pos_w.torch
        stone_quat_w = self._stone.data.root_quat_w.torch
        stone_pos_b = quat_apply_inverse(base_quat_w, stone_pos_w - base_pos_w)
        stone_rest_z = self.stone_half_extents[:, 2]

        # Orientation & Physical Grasp-Width Fit:
        # Compute actual stone width projected along the gripper's closing X-axis so round pebbles never deadlock
        # while elongated stones strongly guide J6 (within [-90, +90] deg) to straddle the narrow width!
        tcp_rot = matrix_from_quat(tcp_quat_w)
        stone_rot = matrix_from_quat(stone_quat_w)
        vertical_align = (-tcp_rot[..., 2, 2]).clamp(min=0.0)
        yaw_roll_align = torch.abs(torch.sum(tcp_rot[..., 0] * stone_rot[..., 0], dim=-1)).clamp(0.0, 1.0)
        sin_roll_err = (1.0 - yaw_roll_align ** 2).clamp(min=0.0).sqrt()
        hx = self.stone_half_extents[:, 0]
        hy = self.stone_half_extents[:, 1]
        grasp_span_m = 2.0 * ((hx * yaw_roll_align) ** 2 + (hy * sin_roll_err) ** 2).sqrt()
        width_fit_score = ((0.044 - grasp_span_m) / 0.014).clamp(0.0, 1.0)

        orient_score = (vertical_align ** 2) * (0.35 * width_fit_score + 0.65 * yaw_roll_align)
        r_orient = orient_score

        # ------------------------------------------------------------------
        # Stage 1 & 2: Overhead Scan (+6.0cm) -> Narrow-Axis Align -> Deep Vertical Insertion
        # ------------------------------------------------------------------
        xy_dist = torch.linalg.norm(jaw_mid_w[:, :2] - stone_pos_w[:, :2], dim=-1)
        hover_z = stone_rest_z + self.cfg.hover_offset_z_m
        deep_grasp_z = torch.maximum(
            stone_rest_z + 0.006,
            torch.full_like(stone_rest_z, self.cfg.min_safe_pad_center_z_m),
        )

        q_grip = self._robot.data.joint_pos.torch[:, self.main_grip_joint_id]
        grasped = self.grasp_load_signal.squeeze(-1)

        # Unlock smooth vertical descent when XY centered, upright, and jaws open;
        # modulate by (0.35 + 0.65 * width_fit_score) so 8x8 ToF zooms in during descent without freezing on round stones!
        vert_gate = ((vertical_align - 0.90) / 0.07).clamp(0.0, 1.0)
        open_gate = torch.where(grasped > 0.5, torch.ones_like(q_grip), ((q_grip - 0.38) / 0.14).clamp(0.0, 1.0))
        xy_gate = ((0.028 - xy_dist) / 0.018).clamp(0.0, 1.0)
        descent_gate = xy_gate * vert_gate * open_gate * (0.35 + 0.65 * width_fit_score)

        pregrasp_target_z = hover_z * (1.0 - descent_gate) + deep_grasp_z * descent_gate
        waypoint_w = torch.cat([stone_pos_w[:, :2], pregrasp_target_z.unsqueeze(-1)], dim=-1)

        wp_dist = torch.linalg.norm(jaw_mid_w - waypoint_w, dim=-1)
        r_waypoint_reach = torch.where(
            grasped > 0.5,
            torch.ones_like(wp_dist),
            1.0 - torch.tanh(4.5 * wp_dist),
        )

        grasp_target_w = torch.cat([stone_pos_w[:, :2], deep_grasp_z.unsqueeze(-1)], dim=-1)
        grasp_dist = torch.linalg.norm(jaw_mid_w - grasp_target_w, dim=-1)
        r_fine_descent = torch.where(
            grasped > 0.5,
            torch.ones_like(grasp_dist),
            descent_gate * (1.0 - torch.tanh(20.0 * grasp_dist)),
        )

        # Anti-diagonal-dive penalty: penalize dropping below hover_z before XY is centered overhead!
        unaligned_factor = ((xy_dist - 0.032) / 0.035).clamp(0.0, 1.0) * (1.0 - grasped)
        p_low_approach = unaligned_factor * ((hover_z - 0.015 - jaw_mid_w[:, 2]).clamp(min=0.0) * 18.0).clamp(max=1.5)

        # ------------------------------------------------------------------
        # Stage 3: Smooth Continuous ToF-Gated Deep Insertion Jaw Closing
        # ------------------------------------------------------------------
        tof_clean_8x8 = self._compute_tof_8x8(noisy=False).view(self.num_envs, 8, 8)
        tof_center_min = tof_clean_8x8[:, 2:6, 2:6].amin(dim=(1, 2))
        tof_target = (0.072 - 1.3 * stone_rest_z).clamp(min=0.038, max=0.060)

        axial_stone_offset = torch.sum((stone_pos_w - jaw_mid_w) * tcp_rot[..., 2], dim=-1)
        margin_from_tip = 0.019 - axial_stone_offset

        # Smooth [0, 1] readiness product (eliminates boolean deadlock while enforcing deep ToF insertion + narrow span!)
        xy_ready = ((0.022 - xy_dist) / 0.012).clamp(0.0, 1.0)
        vert_ready = ((vertical_align - 0.90) / 0.06).clamp(0.0, 1.0)
        width_ready = ((0.044 - grasp_span_m) / 0.012).clamp(0.0, 1.0)
        tof_ready = ((tof_target + 0.008 - tof_center_min) / 0.014).clamp(0.0, 1.0)
        depth_ready = (((0.90 * stone_rest_z).clamp(min=0.010) - min_tip_z) / 0.008).clamp(0.0, 1.0)
        deep_pocket_ready = xy_ready * vert_ready * width_ready * tof_ready * depth_ready

        close_progress = ((0.52 - q_grip) / (0.52 - GRIPPER_URDF_CLOSE_RAD)).clamp(0.0, 1.0)
        close_cmd_intent = (-self.smoothed_actions[:, 6]).clamp(0.0, 1.0)
        close_gate = torch.maximum(deep_pocket_ready, grasped)
        r_close_jaws = close_gate * (0.5 * close_progress + 0.5 * close_cmd_intent)

        # Only penalize premature closing while fingertips are still ABOVE the stone's upper half (prevents landing on stone roof!)
        above_stone = (min_tip_z > (1.5 * stone_rest_z)) & (grasped < 0.5)
        p_premature_close = torch.where(
            above_stone,
            ((0.48 - q_grip).clamp(min=0.0) / 0.50) ** 2,
            torch.zeros_like(q_grip),
        )

        # ------------------------------------------------------------------
        # Stage 4: Deep Full-Pad Pinch & Strict Elevator-Vertical Lift (Zero Scooping!)
        # ------------------------------------------------------------------
        stone_xy_drift = torch.linalg.norm(stone_pos_w[:, :2] - self.stone_init_xy_w, dim=-1)
        jaw_xy_drift = torch.linalg.norm(jaw_mid_w[:, :2] - self.stone_init_xy_w, dim=-1)

        # Penalize shallow tip-pinches (margin_from_tip ~ 1-2mm -> 15% score; >= 0.70*stone_rest_z inside pads -> 100% score!)
        deep_pinch_factor = (margin_from_tip / (0.70 * stone_rest_z).clamp(min=0.006)).clamp(0.15, 1.0)
        in_column_factor = ((0.038 - stone_xy_drift) / 0.022).clamp(0.0, 1.0)
        r_pinch = grasped * in_column_factor * deep_pinch_factor

        stone_lift_h = (stone_pos_w[:, 2] - stone_rest_z).clamp(min=0.0, max=0.10)
        jaw_lift_h = (jaw_mid_w[:, 2] - (stone_rest_z + 0.012)).clamp(min=0.0, max=0.10)
        stone_vel_w = self._stone.data.root_lin_vel_w.torch[:, :3]
        stone_vel_z = stone_vel_w[:, 2]
        stone_vel_xy = torch.linalg.norm(stone_vel_w[:, :2], dim=-1)

        # 1) Gripper perpendicularity to ground (cos^6 of tilt angle -> enforces J2+J3+J4 coordination)
        upright_factor = vertical_align ** 6
        # 2) Pure vertical elevator column on both stone and jaw XY
        xy_column_factor = in_column_factor * (1.0 - 0.80 * torch.tanh(18.0 * jaw_xy_drift))
        vertical_lift_align = upright_factor * xy_column_factor

        lift_height_score = 0.70 * (stone_lift_h / 0.080).clamp(0.0, 1.0) + 0.30 * (jaw_lift_h / 0.085).clamp(0.0, 1.0)
        upward_vel_kick = (stone_lift_h < 0.075).float() * (
            stone_vel_z.clamp(min=-0.20, max=0.20) * 2.0 - stone_vel_xy.clamp(max=0.20) * 1.5
        )
        r_lift_dense = grasped * deep_pinch_factor * vertical_lift_align * (lift_height_score + upward_vel_kick).clamp(min=0.0)

        # Direct anti-scoop penalty active at ALL heights (including Z=0 on the floor!)
        drag_pen = ((stone_xy_drift - 0.012).clamp(min=0.0) / 0.018).clamp(max=2.0) ** 2
        tilt_pen = grasped * ((0.96 - vertical_align).clamp(min=0.0) / 0.10).clamp(max=1.5) ** 2
        p_stone_drag = drag_pen + tilt_pen

        lifted_success = (
            (stone_lift_h > self.cfg.lift_success_delta_z_m)
            & (grasped > 0.5)
            & (vertical_align > 0.94)
            & (stone_xy_drift < 0.030)
        )
        self._episode_succeeded |= lifted_success
        self._best_stone_lift = torch.maximum(self._best_stone_lift, stone_lift_h)
        r_lift_bonus = lifted_success.float() * vertical_lift_align

        # ------------------------------------------------------------------
        # Safety, Fingertip Floor Guard & Smoothness Penalties
        # ------------------------------------------------------------------
        p_action_rate = torch.sum((self.actions - self.previous_actions) ** 2, dim=-1)
        arm_vel = self._robot.data.joint_vel.torch[:, self.arm_joint_ids]
        p_joint_vel = torch.sum(arm_vel ** 2, dim=-1)

        # Impact-aware floor protection:
        # - Gentle slow grazing (< 3.0N upward floor force & <= 4.5cm/s descent) gets 0.0 penalty so small pebbles are grasped fearlessly!
        # - Hard pressing (> 3.0N) or fast downward floor slams get a steep quadratic penalty!
        near_floor = (min_tip_z < 0.0035).float()
        l_net_z = self._left_pad_sensor.data.net_forces_w.torch[:, 0, 2].clamp(min=0.0)
        r_net_z = self._right_pad_sensor.data.net_forces_w.torch[:, 0, 2].clamp(min=0.0)
        l_stone_z = self._left_pad_sensor.data.normal_force_matrix_w.torch[:, 0, 0, 2].abs()
        r_stone_z = self._right_pad_sensor.data.normal_force_matrix_w.torch[:, 0, 0, 2].abs()
        floor_force_z = near_floor * ((l_net_z - l_stone_z).clamp(min=0.0) + (r_net_z - r_stone_z).clamp(min=0.0))

        tcp_vel_z = self._robot.data.body_lin_vel_w.torch[:, self.tcp_body_id, 2]
        down_slam_speed = (-tcp_vel_z - 0.045).clamp(min=0.0)
        force_slam_pen = ((floor_force_z - self.cfg.floor_gentle_force_tol_n).clamp(min=0.0) / 6.0).clamp(max=2.5) ** 2
        vel_slam_pen = (min_tip_z < 0.0025).float() * (down_slam_speed / 0.08).clamp(max=2.5) ** 2
        deep_press_pen = ((-0.001 - min_tip_z).clamp(min=0.0) / 0.002).clamp(max=2.5) ** 2
        p_floor = force_slam_pen + vel_slam_pen + deep_press_pen

        p_awkward, p_limits = self._compute_posture_penalties(stone_pos_b)
        p_self_col, hard_self_col = self._compute_self_and_rover_collision()
        self.self_collision_violation[:] = hard_self_col

        terms = {
            "waypoint_reach": self.cfg.rew_waypoint_reach_scale * r_waypoint_reach,
            "fine_descent": self.cfg.rew_fine_descent_scale * r_fine_descent,
            "orient": self.cfg.rew_orient_scale * r_orient,
            "close_jaws": self.cfg.rew_close_jaws_scale * r_close_jaws,
            "pinch_grasp": self.cfg.rew_pinch_grasp_scale * r_pinch,
            "lift_dense": self.cfg.rew_lift_dense_scale * r_lift_dense,
            "lift_bonus": self.cfg.rew_lift_success_bonus * r_lift_bonus,
            "low_approach": self.cfg.pen_low_approach_scale * p_low_approach,
            "stone_drag": self.cfg.pen_stone_drag_scale * p_stone_drag,
            "premature_close": self.cfg.pen_premature_close_scale * p_premature_close,
            "action_rate": self.cfg.pen_action_rate_scale * p_action_rate,
            "joint_vel": self.cfg.pen_joint_vel_scale * p_joint_vel,
            "floor_collision": self.cfg.pen_floor_collision_scale * p_floor,
            "awkward_posture": self.cfg.pen_awkward_posture_scale * p_awkward,
            "joint_limits": self.cfg.pen_joint_limits_scale * p_limits,
            "self_collision": self.cfg.pen_self_collision_scale * p_self_col,
        }

        total_rew = torch.zeros(self.num_envs, device=self.device)
        for name, val in terms.items():
            step_val = val * self.step_dt
            total_rew += step_val
            self._episode_reward_sums[name] += step_val
        return total_rew

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        stone_pos_w = self._stone.data.root_pos_w.torch
        env_origins = self.scene.env_origins
        rel_xy = stone_pos_w[:, :2] - env_origins[:, :2]
        out_of_bounds = (rel_xy[:, 0] < 0.16) | (rel_xy[:, 0] > 0.62) | (rel_xy[:, 1].abs() > 0.28)
        terminated = out_of_bounds | self.self_collision_violation
        time_out = self.episode_length_buf >= self.max_episode_length
        return terminated, time_out

    def _reset_idx(self, env_ids: Sequence[int] | None) -> None:
        if env_ids is None:
            env_ids = self._robot._ALL_INDICES
        if isinstance(env_ids, slice):
            env_ids = torch.arange(self.num_envs, device=self.device)
        elif not isinstance(env_ids, torch.Tensor):
            env_ids = torch.tensor(env_ids, device=self.device, dtype=torch.long)

        n = len(env_ids)
        if n == 0:
            return

        log = self.extras.setdefault("log", {})
        log["Metrics/grasp_lift_success_rate"] = self._episode_succeeded[env_ids].float().mean()
        log["Metrics/max_stone_lift_m"] = self._best_stone_lift[env_ids].mean()
        log["Metrics/self_collision_rate"] = self.self_collision_violation[env_ids].float().mean()
        for name, ep_sum in self._episode_reward_sums.items():
            log[f"Episode_Reward/{name}"] = ep_sum[env_ids].mean() / self.max_episode_length_s
            index_fill_(ep_sum, env_ids, 0.0)

        super()._reset_idx(env_ids)

        q_pos = self._robot.data.default_joint_pos.torch[env_ids].clone()
        q_vel = torch.zeros_like(q_pos)
        q_pos[:, self.arm_joint_ids] += (torch.rand((n, 6), device=self.device) - 0.5) * 0.08
        q_pos[:, self.arm_joint_ids] = torch.clamp(
            q_pos[:, self.arm_joint_ids], self.arm_pos_low.unsqueeze(0), self.arm_pos_high.unsqueeze(0)
        )
        self._robot.write_joint_position_to_sim_index(position=q_pos, env_ids=env_ids)
        self._robot.write_joint_velocity_to_sim_index(velocity=q_vel, env_ids=env_ids)

        self.arm_targets[env_ids] = q_pos[:, self.arm_joint_ids]
        self.grip_target_1d[env_ids] = GRIPPER_URDF_OPEN_RAD

        origins = self.scene.env_origins[env_ids]
        rx = self.cfg.stone_x_range[0] + torch.rand(n, device=self.device) * (
            self.cfg.stone_x_range[1] - self.cfg.stone_x_range[0]
        )
        ry = self.cfg.stone_y_range[0] + torch.rand(n, device=self.device) * (
            self.cfg.stone_y_range[1] - self.cfg.stone_y_range[0]
        )
        rz = self.stone_half_extents[env_ids, 2] + 0.002
        stone_pos = torch.stack([origins[:, 0] + rx, origins[:, 1] + ry, origins[:, 2] + rz], dim=-1)
        self.stone_init_xy_w[env_ids] = stone_pos[:, :2]

        yaw = (torch.rand(n, device=self.device) * 2.0 - 1.0) * math.pi
        zeros = torch.zeros_like(yaw)
        stone_quat = quat_from_euler_xyz(zeros, zeros, yaw)
        stone_pose = torch.cat([stone_pos, stone_quat], dim=-1)
        stone_vel = torch.zeros((n, 6), device=self.device)

        self._stone.write_root_pose_to_sim_index(root_pose=stone_pose, env_ids=env_ids)
        self._stone.write_root_velocity_to_sim_index(root_velocity=stone_vel, env_ids=env_ids)

        bias_xy = (torch.rand((n, 2), device=self.device) * 2.0 - 1.0) * self.cfg.d455_bias_xy_max
        bias_z = (torch.rand((n, 1), device=self.device) * 2.0 - 1.0) * self.cfg.d455_bias_z_max
        self.d455_episode_bias[env_ids] = torch.cat([bias_xy, bias_z], dim=-1)

        # Initialize gripper action comfortably wide-open (+0.85 -> ~+0.53 rad) so jaws clear stone width during descent!
        index_fill_(self.actions, env_ids, 0.0)
        self.actions[env_ids, 6] = 0.85
        index_fill_(self.previous_actions, env_ids, 0.0)
        self.previous_actions[env_ids, 6] = 0.85
        index_fill_(self.smoothed_actions, env_ids, 0.0)
        self.smoothed_actions[env_ids, 6] = 0.85
        index_fill_(self.grasp_load_signal, env_ids, 0.0)
        index_fill_(self.self_collision_violation, env_ids, False)
        index_fill_(self._episode_succeeded, env_ids, False)
        index_fill_(self._best_stone_lift, env_ids, 0.0)
