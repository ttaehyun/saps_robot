#!/usr/bin/env python3
"""Convert saps_robot.urdf into a layered USD asset for Isaac Sim 6.2 / Isaac Lab 3.0."""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab.physics import PhysicsCfg

REPO_ROOT = Path(__file__).resolve().parents[2]
URDF_PATH = REPO_ROOT / "saps_rl" / "assets" / "saps_robot.urdf"
USD_OUT_DIR = REPO_ROOT / "saps_rl" / "assets" / "usd"
BRINGUP_DIR = REPO_ROOT / "saps_ws" / "src" / "saps_bringup"

parser = argparse.ArgumentParser(description="Convert SAPS robot URDF to USD.")
add_launcher_args(parser)
args_cli = parser.parse_args()
args_cli.headless = True
args_cli.require_kit = True
args_cli.physics = "isaacsim_physx"


def main() -> None:
    from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg

    if USD_OUT_DIR.exists():
        shutil.rmtree(USD_OUT_DIR)

    cfg = UrdfConverterCfg(
        asset_path=str(URDF_PATH),
        usd_dir=str(USD_OUT_DIR),
        fix_base=False,
        merge_fixed_joints=False,
        link_density=1100.0,
        collision_type="Convex Decomposition",
        self_collision=False,
        force_usd_conversion=True,
        robot_type="Manipulator",
        ros_package_paths=[{"name": "saps_bringup", "path": str(BRINGUP_DIR)}],
        joint_drive=UrdfConverterCfg.JointDriveCfg(
            gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(
                stiffness=400.0,
                damping=40.0,
            ),
            target_type="position",
        ),
    )

    with launch_simulation(cfg=PhysicsCfg(), launcher_args=args_cli):
        converter = UrdfConverter(cfg)
        from pxr import PhysxSchema, Usd

        physx_layer_path = Path(converter.usd_path).parent / "payloads" / "Physics" / "physx.usda"
        if physx_layer_path.is_file():
            stage = Usd.Stage.Open(str(physx_layer_path))
            for pad_path in (
                "/saps_robot/Geometry/base_link/arm_base_link/arm_link1/arm_link2/arm_link3/arm_link4/arm_link5/arm_link6/gripper_left_gear_link/gripper_left_frame/gripper_left_pad_link/box_1",
                "/saps_robot/Geometry/base_link/arm_base_link/arm_link1/arm_link2/arm_link3/arm_link4/arm_link5/arm_link6/gripper_right_gear_link/gripper_right_finger_link/gripper_right_pad_link/box_1",
            ):
                prim = stage.OverridePrim(pad_path)
                pcol = PhysxSchema.PhysxCollisionAPI.Apply(prim)
                pcol.CreateContactOffsetAttr(0.0025)
                pcol.CreateRestOffsetAttr(0.0)
            stage.GetRootLayer().Save()
        print("=" * 80)
        print(f"SUCCESS! Generated USD path: {converter.usd_path}")
        print("=" * 80)


if __name__ == "__main__":
    main()
