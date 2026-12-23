#!/usr/bin/env python3
"""Visually inspect the SAPS Arm Grasping RL Environment (robots, 3mm silicone pads, stones, 8x8 ToF laser grid, and D455 target) before training."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab.physics import PhysicsCfg

parser = argparse.ArgumentParser(description="Inspect SAPS Arm Grasping RL Environment in Isaac Sim 6.2 GUI.")
parser.add_argument("--num_envs", type=int, default=12, help="Number of parallel environments to display (default: 12 to show all 12 stone shapes).")
parser.add_argument(
    "--mode",
    type=str,
    default="scan",
    choices=["scan", "static", "random"],
    help="'scan': gently hover over stone to show 8x8 ToF & gripper | 'static': hold Home Pose | 'random': random RL actions.",
)
parser.add_argument("--headless", action="store_true", help="Run headless sanity check.")
parser.add_argument("--steps", type=int, default=60, help="Number of steps when --headless is set.")
add_launcher_args(parser)
args_cli = parser.parse_args()
args_cli.require_kit = True
args_cli.physics = "isaacsim_physx"
if not args_cli.headless and not args_cli.visualizer:
    args_cli.visualizer = ["kit"]


def main() -> None:
    import gymnasium as gym
    import torch

    import isaaclab.sim as sim_utils
    from isaaclab.markers import VisualizationMarkers, VisualizationMarkersCfg
    from isaaclab.utils.math import quat_apply

    import saps_rl  # noqa: F401
    from saps_rl.saps_arm_grasp_env import SapsArmGraspEnv, SapsArmGraspEnvCfg

    env_cfg = SapsArmGraspEnvCfg()
    env_cfg.scene.num_envs = args_cli.num_envs
    env_cfg.episode_length_s = 5.0  # Auto-respawn stones at new random poses every 5 seconds!
    env_cfg.sim.device = args_cli.device
    env_cfg.seed = 42

    with launch_simulation(cfg=PhysicsCfg(), launcher_args=args_cli) as physics_cfg:
        env_cfg.sim.physics = physics_cfg
        gym_env = gym.make("Saps-Arm-Grasp-v0", cfg=env_cfg)
        raw_env: SapsArmGraspEnv = gym_env.unwrapped

        try:
            # Visual markers for 8x8 ToF rays (0 = floor hit [cyan], 1 = stone hit [neon green]) & D455 target [amber]
            tof_marker_cfg = VisualizationMarkersCfg(
                prim_path="/World/Visuals/TofLaserGrid",
                markers={
                    "floor_hit": sim_utils.SphereCfg(
                        radius=0.0035,
                        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.1, 0.75, 0.95)),
                    ),
                    "stone_hit": sim_utils.SphereCfg(
                        radius=0.0055,
                        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.1, 1.0, 0.2)),
                    ),
                },
            )
            d455_marker_cfg = VisualizationMarkersCfg(
                prim_path="/World/Visuals/D455NoisyTarget",
                markers={
                    "d455_est": sim_utils.SphereCfg(
                        radius=0.009,
                        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(1.0, 0.80, 0.0)),
                    ),
                },
            )
            tof_markers = VisualizationMarkers(tof_marker_cfg)
            d455_markers = VisualizationMarkers(d455_marker_cfg)

            obs, _ = gym_env.reset()

            # Aim camera nicely at env_0's rover, arm, 8x8 ToF grid, and stone
            if not args_cli.headless:
                orig0 = raw_env.scene.env_origins[0].cpu().tolist()
                raw_env.sim.set_camera_view(
                    eye=(orig0[0] + 0.85, orig0[1] + 0.75, 0.62),
                    target=(orig0[0] + 0.28, orig0[1], 0.14),
                )

            print("=" * 80)
            print("[SAPS RL Environment Inspector]")
            print(f"  Envs displayed : {args_cli.num_envs} (stones re-randomize every 5s)")
            print(f"  Motion mode    : {args_cli.mode}")
            print("  Visual Legend  :")
            print("    - Cyan dots   (64/env) : VL53L8CX 8x8 ToF rays hitting ground")
            print("    - Green dots           : VL53L8CX 8x8 ToF rays detecting elevated stone!")
            print("    - Yellow ball (1/env)  : Noisy D455 3D target hint (+-2cm camera error)")
            print("=" * 80)

            step = 0
            step_dt = raw_env.step_dt
            max_steps = args_cli.steps if args_cli.headless else 10_000_000
            while step < max_steps:
                t_start = time.perf_counter()
                if not args_cli.headless:
                    if not any(v.is_running() and not v.is_closed for v in raw_env.sim.visualizers):
                        break

                t = step * raw_env.step_dt
                act = torch.zeros((args_cli.num_envs, 7), device=raw_env.device)

                if args_cli.mode == "static":
                    act[:, 6] = 1.0  # Keep gripper open in Home Pose
                elif args_cli.mode == "random":
                    act = torch.randn_like(act) * 0.5
                else:
                    # "scan": dip arm forward over the stone so the 8x8 ToF cone illuminates the stone & cycle gripper
                    ep_t = (raw_env.episode_length_buf.float() * raw_env.step_dt).unsqueeze(-1)
                    act[:, 0] = 0.35 * torch.sin(2.0 * ep_t.squeeze(-1))          # Sweep base yaw (J1)
                    act[:, 1] = torch.where(ep_t.squeeze(-1) < 1.5, 0.45, 0.0)   # Lower shoulder forward over stone
                    act[:, 4] = torch.where(ep_t.squeeze(-1) < 1.5, 0.35, 0.0)   # Point palm ToF downward
                    act[:, 5] = 0.6 * torch.sin(2.5 * ep_t.squeeze(-1))           # Rotate wrist roll (J6)
                    act[:, 6] = torch.sin(2.2 * ep_t.squeeze(-1))                 # Open & close 3mm silicone pads

                obs, _, _, _, _ = gym_env.step(act)

                # Update 3D visual markers from live observation tensor
                policy_obs = obs["policy"]
                tof_dists = policy_obs[:, 17:81]  # [N, 64]
                noisy_stone_b = policy_obs[:, 14:17]  # [N, 3] in base_link frame

                tof_pos_w = raw_env._robot.data.body_pos_w.torch[:, raw_env.tof_body_id]
                tof_quat_w = raw_env._robot.data.body_quat_w.torch[:, raw_env.tof_body_id]
                dirs_local = raw_env.tof_dirs_local.unsqueeze(0).expand(args_cli.num_envs, -1, -1)
                dirs_w = quat_apply(tof_quat_w.unsqueeze(1).expand(-1, 64, -1), dirs_local)

                hit_pts_w = tof_pos_w.unsqueeze(1) + dirs_w * tof_dists.unsqueeze(-1)  # [N, 64, 3]
                valid_mask = tof_dists < (raw_env.cfg.tof_max_range - 0.005)
                # Hide maxed-out (0.40m) rays underground so only actual surface hits show cleanly
                vis_pts = torch.where(valid_mask.unsqueeze(-1), hit_pts_w, torch.tensor([0.0, 0.0, -5.0], device=raw_env.device))
                is_elevated = (hit_pts_w[..., 2] > 0.008) & valid_mask
                proto_idx = is_elevated.long().reshape(-1)

                tof_markers.visualize(
                    translations=vis_pts.reshape(-1, 3),
                    marker_indices=proto_idx,
                )

                base_pos_w = raw_env._robot.data.body_pos_w.torch[:, raw_env.base_body_id]
                base_quat_w = raw_env._robot.data.body_quat_w.torch[:, raw_env.base_body_id]
                d455_pos_w = base_pos_w + quat_apply(base_quat_w, noisy_stone_b)
                d455_markers.visualize(translations=d455_pos_w)

                step += 1
                if not args_cli.headless:
                    remain = step_dt - (time.perf_counter() - t_start)
                    if remain > 0.0:
                        time.sleep(remain)
        finally:
            gym_env.close()


if __name__ == "__main__":
    main()
