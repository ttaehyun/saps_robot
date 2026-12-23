#!/usr/bin/env python3
"""Train SAPS 6-DOF Arm Grasping Policy (PPO + MLP [256, 128, 64]) and export ONNX for Jetson Orin Nano."""

from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab.physics import PhysicsCfg

parser = argparse.ArgumentParser(description="Train SAPS Arm Grasping Policy with RSL-RL PPO.")
parser.add_argument("--num_envs", type=int, default=1024, help="Number of parallel environments on GPU.")
parser.add_argument("--max_iterations", type=int, default=800, help="Number of PPO training iterations.")
parser.add_argument("--seed", type=int, default=42, help="Random seed.")
parser.add_argument("--gui", action="store_true", help="Open Isaac Sim 6.2 GUI viewport during training.")
parser.add_argument("--resume", type=str, default=None, help="Optional path to a .pt checkpoint to resume from.")
parser.add_argument("--resume_min_std", type=float, default=0.22, help="Re-warm minimum action std when resuming so policy explores new grasps/postures.")
add_launcher_args(parser)
args_cli = parser.parse_args()
args_cli.require_kit = True
args_cli.physics = "isaacsim_physx"
if args_cli.gui and not args_cli.visualizer:
    args_cli.visualizer = ["kit"]


def main() -> None:
    import gymnasium as gym
    import torch

    from isaaclab.utils.seed import configure_seed
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, check_rsl_rl_version, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg

    import saps_rl  # noqa: F401
    from saps_rl.saps_arm_grasp_env import SapsArmGraspEnvCfg
    from saps_rl.saps_ppo_cfg import SapsArmPPORunnerCfg

    installed_ver = check_rsl_rl_version()

    env_cfg = SapsArmGraspEnvCfg()
    env_cfg.scene.num_envs = args_cli.num_envs
    env_cfg.sim.device = args_cli.device
    env_cfg.seed = args_cli.seed

    agent_cfg = SapsArmPPORunnerCfg()
    agent_cfg.max_iterations = args_cli.max_iterations
    agent_cfg.seed = args_cli.seed
    agent_cfg.device = args_cli.device
    agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, installed_ver)

    run_stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    log_dir = REPO_ROOT / "saps_rl" / "logs" / agent_cfg.experiment_name / run_stamp
    log_dir.mkdir(parents=True, exist_ok=True)

    with launch_simulation(cfg=PhysicsCfg(), launcher_args=args_cli) as physics_cfg:
        env_cfg.sim.physics = physics_cfg
        env = gym.make("Saps-Arm-Grasp-v0", cfg=env_cfg)
        try:
            if args_cli.gui:
                orig0 = env.unwrapped.scene.env_origins[0].cpu().tolist()
                env.unwrapped.sim.set_camera_view(
                    eye=(orig0[0] + 1.8, orig0[1] + 1.8, 1.3),
                    target=(orig0[0] + 0.3, orig0[1], 0.15),
                )
            vec_env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
            runner = create_rsl_rl_runner(vec_env, agent_cfg, log_dir=str(log_dir))
            configure_seed(env_cfg.seed, torch_deterministic=False)

            if args_cli.resume:
                print(f"[INFO] Resuming checkpoint from: {args_cli.resume}")
                runner.load(args_cli.resume)
                actor_dist = getattr(runner.alg, "_raw_actor", getattr(runner.alg, "actor", None))
                if actor_dist is not None and hasattr(actor_dist, "distribution") and hasattr(actor_dist.distribution, "std_param"):
                    with torch.no_grad():
                        actor_dist.distribution.std_param.clamp_(min=args_cli.resume_min_std, max=0.55)
                    print(f"[INFO] Re-warmed action std to >= {args_cli.resume_min_std:.2f} for fine-tuning exploration.")

            print("=" * 80)
            print(f"[SAPS RL] Starting PPO Training: {args_cli.num_envs} envs x {args_cli.max_iterations} iters")
            print(f"[SAPS RL] Observation dim = 88 | Action dim = 7 | Network = MLP [256, 128, 64]")
            print(f"[SAPS RL] Logs & checkpoints -> {log_dir}")
            print("=" * 80)

            runner.learn(num_learning_iterations=agent_cfg.max_iterations, init_at_random_ep_len=True)

            export_dir = log_dir / "exported"
            export_dir.mkdir(parents=True, exist_ok=True)
            runner.export_policy_to_jit(path=str(export_dir), filename="saps_arm_grasp.pt")
            runner.export_policy_to_onnx(path=str(export_dir), filename="saps_arm_grasp.onnx")
            print("=" * 80)
            print(f"[SAPS RL] Training complete! Exported Jetson-ready ONNX policy:")
            print(f"  -> {export_dir / 'saps_arm_grasp.onnx'}")
            print("=" * 80)
        finally:
            env.close()


if __name__ == "__main__":
    main()
