#!/usr/bin/env python3
"""Verify and visually preview SAPS robot USD articulation, 6-DOF arm, 4-bar gripper, and ToF frame."""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab.physics import PhysicsCfg

parser = argparse.ArgumentParser(description="Preview and verify SAPS robot in Isaac Sim 6.2.")
parser.add_argument("--headless", action="store_true", help="Run automated verification without opening a GUI window.")
parser.add_argument("--steps", type=int, default=180, help="Number of physics steps in headless verification.")
add_launcher_args(parser)
args_cli = parser.parse_args()
args_cli.require_kit = True
args_cli.physics = "isaacsim_physx"
if not args_cli.headless and not args_cli.visualizer:
    args_cli.visualizer = ["kit"]


def main() -> None:
    import torch
    import isaaclab.sim as sim_utils
    from isaaclab.assets import Articulation, AssetBaseCfg
    from isaaclab.scene import InteractiveSceneCfg
    from isaaclab.utils import configclass, instantiate

    from saps_rl.saps_robot_cfg import ARM_JOINT_NAMES, GRIPPER_JOINT_MULTIPLIERS, SAPS_ROBOT_CFG, expand_gripper_mimic_targets

    @configclass
    class PreviewSceneCfg(InteractiveSceneCfg):
        ground = AssetBaseCfg(
            prim_path="/World/GroundPlane",
            spawn=sim_utils.GroundPlaneCfg(),
        )
        light = AssetBaseCfg(
            prim_path="/World/DomeLight",
            spawn=sim_utils.DomeLightCfg(intensity=2500.0, color=(0.85, 0.85, 0.85)),
        )
        robot = SAPS_ROBOT_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

    with launch_simulation(cfg=PhysicsCfg(), launcher_args=args_cli) as physics_cfg:
        sim_cfg = sim_utils.SimulationCfg(dt=1.0 / 120.0, device=args_cli.device, physics=physics_cfg)
        sim = sim_utils.SimulationContext(sim_cfg)
        if not args_cli.headless:
            sim.set_camera_view(eye=(0.95, 0.85, 0.75), target=(0.25, 0.0, 0.25))

        scene_cfg = PreviewSceneCfg(num_envs=1, env_spacing=2.0)
        scene = instantiate(scene_cfg)
        sim.reset()

        robot: Articulation = scene["robot"]
        arm_ids, _ = robot.find_joints(ARM_JOINT_NAMES, preserve_order=True)
        grip_ids, _ = robot.find_joints(list(GRIPPER_JOINT_MULTIPLIERS.keys()), preserve_order=True)
        main_grip_id = robot.find_joints(["gripper_left_joint"])[0][0]
        tcp_id = robot.find_bodies("gripper_tcp_link")[0][0]
        tof_id = robot.find_bodies("tof_link")[0][0]
        lf_id = robot.find_bodies("gripper_left_frame")[0][0]
        rf_id = robot.find_bodies("gripper_right_finger_link")[0][0]

        print("=" * 80)
        print(f"Loaded SAPS Robot Articulation! Bodies ({robot.num_bodies}): {robot.body_names}")
        print(f"Joints ({robot.num_joints}): {robot.joint_names}")
        print("=" * 80)

        # Quick jaw width calibration sweep in headless mode
        if args_cli.headless:
            for test_q in (-0.25, 0.0, 0.20, 0.60, 1.20, 1.50):
                q_tensor = robot.data.default_joint_pos.clone()
                q_grip = torch.tensor([[test_q]], device=robot.device)
                q_tensor[:, grip_ids] = expand_gripper_mimic_targets(q_grip)
                robot.write_joint_state_to_sim(q_tensor, torch.zeros_like(q_tensor))
                scene.write_data_to_sim()
                sim.step(render=False)
                scene.update(dt=sim.get_physics_dt())
                lf_pos = robot.data.body_pos_w[0, lf_id]
                rf_pos = robot.data.body_pos_w[0, rf_id]
                jaw_dist = torch.norm(lf_pos - rf_pos).item() * 1000.0
                print(f"  [Gripper Check] gripper_left_joint = {test_q:+.2f} rad -> Finger frame spacing = {jaw_dist:.1f} mm")

        # Dynamic motion test (smooth arm wave + gripper open/close)
        step = 0
        max_steps = args_cli.steps if args_cli.headless else 10_000_000
        while step < max_steps:
            if not args_cli.headless:
                if not any(v.is_running() and not v.is_closed for v in sim.visualizers):
                    break

            t = step * sim.get_physics_dt()
            arm_targets = torch.tensor(
                [[
                    0.35 * math.sin(1.2 * t),
                    0.35 + 0.20 * math.sin(1.5 * t),
                    0.90 - 0.20 * math.sin(1.5 * t),
                    0.50 + 0.25 * math.cos(1.5 * t),
                    0.50,
                    0.60 * math.sin(2.0 * t),
                ]],
                device=robot.device,
            )
            grip_angle = 0.20 + 0.40 * math.sin(2.5 * t)  # Sweeps smoothly between -0.20 (close) and +0.60 rad (open)

            robot.set_joint_position_target(arm_targets, joint_ids=arm_ids)
            robot.set_joint_position_target(torch.tensor([[grip_angle]], device=robot.device), joint_ids=[main_grip_id])
            scene.write_data_to_sim()
            sim.step(render=not args_cli.headless)
            scene.update(dt=sim.get_physics_dt())
            step += 1

        tcp_pos = robot.data.body_pos_w[0, tcp_id].tolist()
        tof_pos = robot.data.body_pos_w[0, tof_id].tolist()
        arm_q = robot.data.joint_pos[0, arm_ids].tolist()
        print("=" * 80)
        print(f"Verification Complete ({step} physics steps @ 120Hz)!")
        print(f"  Final 6-DOF Arm Joint Pos [rad]: {[round(v, 3) for v in arm_q]}")
        print(f"  gripper_tcp_link World Pos [m] : {[round(v, 4) for v in tcp_pos]}")
        print(f"  tof_link World Pos [m]         : {[round(v, 4) for v in tof_pos]}")
        print("=" * 80)


if __name__ == "__main__":
    main()
