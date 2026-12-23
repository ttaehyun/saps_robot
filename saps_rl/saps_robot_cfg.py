"""Articulation configuration for the SAPS 6-DOF Mobile Manipulator in Isaac Lab 3.0."""

from __future__ import annotations

from pathlib import Path
import torch

from isaaclab_newton.sim.schemas import NewtonArticulationCfg
from isaaclab_physx.sim.schemas import PhysxArticulationCfg, PhysxRigidBodyCfg

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg

ASSETS_DIR = Path(__file__).resolve().parent / "assets"
SAPS_USD_PATH = ASSETS_DIR / "usd" / "saps_robot" / "saps_robot.usda"

ARM_JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]

# Real hardware max joint velocities [rad/s] from saps_arm_can/config/arm_params.yaml
ARM_MAX_VEL_RAD_S = (0.42, 1.05, 1.05, 1.57, 1.57, 3.14)

# Real calibrated Home Pose [rad] from saps_arm_can/config/saps_arm_custom_poses.json
REAL_HOME_POSE_RAD = (0.0000, -0.5309, 1.2059, 1.2545, 0.0010, 0.5407)

# Gripper angle limits in URDF [rad]
# Real AX-18: 0.20 rad (open) ~ 1.5329 rad (closed) <-> URDF: +0.60 rad (open) ~ -0.32 rad (closed on 3mm pads)
GRIPPER_URDF_OPEN_RAD = 0.60
GRIPPER_URDF_CLOSE_RAD = -0.32

GRIPPER_JOINT_MULTIPLIERS: dict[str, float] = {
    "gripper_left_joint": 1.0,
    "gripper_left_finger_joint": -1.0,
    "gripper_left_bar_joint": 1.0,
    "gripper_right_gear_joint": 1.0,
    "gripper_right_finger_joint": -1.0,
    "gripper_right_bar_joint": 1.0,
}

GRIPPER_MIMIC_FOLLOWER_JOINTS = [
    "gripper_left_finger_joint",
    "gripper_left_bar_joint",
    "gripper_right_gear_joint",
    "gripper_right_finger_joint",
    "gripper_right_bar_joint",
]

SAPS_ROBOT_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=str(SAPS_USD_PATH),
        variants={"Physics": "physx"},
        fix_root_link=True,
        activate_contact_sensors=True,
        rigid_props=PhysxRigidBodyCfg(
            disable_gravity=False,
            max_depenetration_velocity=5.0,
        ),
        articulation_props=[
            PhysxArticulationCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=16,
                solver_velocity_iteration_count=2,
            ),
            NewtonArticulationCfg(self_collision_enabled=False),
        ],
    ),
    # Wheel radius = 0.040m, wheel_offset_z = 0.018m -> base_link sits at Z = +0.022m on flat ground
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.022),
        joint_pos={
            ".*_wheel_joint": 0.0,
            "joint1": REAL_HOME_POSE_RAD[0],
            "joint2": REAL_HOME_POSE_RAD[1],
            "joint3": REAL_HOME_POSE_RAD[2],
            "joint4": REAL_HOME_POSE_RAD[3],
            "joint5": REAL_HOME_POSE_RAD[4],
            "joint6": REAL_HOME_POSE_RAD[5],
            "gripper_left_joint": GRIPPER_URDF_OPEN_RAD,
            "gripper_left_finger_joint": -GRIPPER_URDF_OPEN_RAD,
            "gripper_left_bar_joint": GRIPPER_URDF_OPEN_RAD,
            "gripper_right_gear_joint": GRIPPER_URDF_OPEN_RAD,
            "gripper_right_finger_joint": -GRIPPER_URDF_OPEN_RAD,
            "gripper_right_bar_joint": GRIPPER_URDF_OPEN_RAD,
        },
    ),
    actuators={
        "wheels_braked": ImplicitActuatorCfg(
            joint_names_expr=[".*_wheel_joint"],
            stiffness=0.0,
            damping=100.0,
        ),
        "arm": ImplicitActuatorCfg(
            joint_names_expr=ARM_JOINT_NAMES,
            joint_effort_limit={
                "joint1": 15.0,
                "joint[2-3]": 35.0,
                "joint[4-5]": 15.0,
                "joint6": 5.0,
            },
            joint_velocity_limit={
                "joint1": 0.42,
                "joint[2-3]": 1.05,
                "joint[4-5]": 1.57,
                "joint6": 3.14,
            },
            stiffness=650.0,
            damping=55.0,
            armature=1e-2,
        ),
        # Single Dynamixel AX-18 servo driving gripper_left_joint (~5-11N realistic pinch force)
        "gripper": ImplicitActuatorCfg(
            joint_names_expr=["gripper_left_joint"],
            joint_effort_limit=0.75,
            joint_velocity_limit=2.5,
            stiffness=28.0,
            damping=3.0,
            armature=1e-3,
        ),
        # 5 passive 4-bar follower joints strictly coupled via USD NewtonMimicAPI -> 0.00 deg parallel jaws!
        "gripper_mimic": ImplicitActuatorCfg(
            joint_names_expr=GRIPPER_MIMIC_FOLLOWER_JOINTS,
            stiffness=0.0,
            damping=0.0,
            armature=1e-4,
        ),
    },
    soft_joint_pos_limit_factor=0.95,
)


def expand_gripper_mimic_targets(q_grip: torch.Tensor) -> torch.Tensor:
    """Expand 1D gripper angle [N, 1] into synchronized 6-joint 4-bar linkage targets [N, 6]."""
    mults = torch.tensor(
        list(GRIPPER_JOINT_MULTIPLIERS.values()),
        device=q_grip.device,
        dtype=q_grip.dtype,
    )
    return q_grip * mults.unsqueeze(0)
