#!/usr/bin/env python3
"""Evaluate / visually play a trained SAPS Arm Grasping checkpoint at real-time 1x speed (30Hz) and verify ONNX export."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab.physics import PhysicsCfg

parser = argparse.ArgumentParser(description="Play trained SAPS Arm Grasping PPO policy.")
parser.add_argument("--checkpoint", type=str, default=None, help="Path to model_*.pt (defaults to latest run).")
parser.add_argument("--num_envs", type=int, default=12, help="Number of parallel environments to visualize.")
parser.add_argument("--speed_scale", type=float, default=1.0, help="Runtime arm velocity multiplier (e.g. 0.6 for slower motion).")
parser.add_argument("--fast", action="store_true", help="Disable real-time 30Hz pacing (play as fast as GPU renders).")
parser.add_argument("--headless", action="store_true", help="Run evaluation headless without opening GUI.")
parser.add_argument("--steps", type=int, default=420, help="Steps to evaluate in headless mode.")
parser.add_argument("--debug_contact", action="store_true", help="Print gripper pad contact forces every few steps.")
parser.add_argument("--debug_env", type=int, default=0, help="Env index to print contact debug info for.")
parser.add_argument("--debug_every", type=int, default=3, help="Print contact debug info every N policy steps.")
parser.add_argument(
    "--hybrid_ik",
    action="store_true",
    help="Hybrid mode: RL picks & lifts +6cm, then 6-DOF Analytical IK + 5th-Order Quintic Spline carries & drops into rear basket with 3D GUI trajectory lines.",
)
add_launcher_args(parser)
args_cli = parser.parse_args()
args_cli.require_kit = True
args_cli.physics = "isaacsim_physx"
if not args_cli.headless and not args_cli.visualizer:
    args_cli.visualizer = ["kit"]


def find_latest_checkpoint() -> Path:
    logs_root = REPO_ROOT / "saps_rl" / "logs" / "saps_arm_grasp"
    pts = sorted(logs_root.glob("*/model_*.pt"), key=lambda p: p.stat().st_mtime)
    if not pts:
        raise FileNotFoundError(f"No trained model_*.pt checkpoints found under {logs_root}")
    return pts[-1]


def main() -> None:
    import gymnasium as gym
    import numpy as np
    import onnxruntime as ort
    import torch

    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, check_rsl_rl_version, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg

    import saps_rl  # noqa: F401
    from saps_rl.saps_arm_grasp_env import SapsArmGraspEnvCfg
    from saps_rl.saps_ppo_cfg import SapsArmPPORunnerCfg

    ckpt_path = Path(args_cli.checkpoint) if args_cli.checkpoint else find_latest_checkpoint()
    installed_ver = check_rsl_rl_version()

    env_cfg = SapsArmGraspEnvCfg()
    env_cfg.scene.num_envs = args_cli.num_envs
    env_cfg.sim.device = args_cli.device

    agent_cfg = SapsArmPPORunnerCfg()
    agent_cfg.device = args_cli.device
    agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, installed_ver)

    with launch_simulation(cfg=PhysicsCfg(), launcher_args=args_cli) as physics_cfg:
        env_cfg.sim.physics = physics_cfg
        env = gym.make("Saps-Arm-Grasp-v0", cfg=env_cfg)
        raw_env = env.unwrapped
        raw_env.runtime_speed_scale = args_cli.speed_scale
        try:
            if not args_cli.headless:
                orig0 = raw_env.scene.env_origins[0].cpu().tolist()
                raw_env.sim.set_camera_view(
                    eye=(orig0[0] + 1.05, orig0[1] + 0.95, 0.72),
                    target=(orig0[0] + 0.32, orig0[1], 0.12),
                )
            vec_env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
            runner = create_rsl_rl_runner(vec_env, agent_cfg, log_dir=None)
            runner.load(str(ckpt_path))
            policy = runner.get_inference_policy(device=raw_env.device)

            export_dir = ckpt_path.parent / "exported"
            export_dir.mkdir(parents=True, exist_ok=True)
            onnx_file = export_dir / "saps_arm_grasp.onnx"
            runner.export_policy_to_onnx(path=str(export_dir), filename="saps_arm_grasp.onnx")

            sess = ort.InferenceSession(str(onnx_file), providers=["CPUExecutionProvider"])
            in_name = sess.get_inputs()[0].name
            dummy_obs = np.zeros((1, 88), dtype=np.float32)
            onnx_out = sess.run(None, {in_name: dummy_obs})[0]
            print("=" * 80)
            print(f"[Playing Checkpoint] {ckpt_path}")
            print(
                f"[Playback Mode]      {'Hybrid (RL Pick + 5th-Order Quintic IK Drop)' if args_cli.hybrid_ik else 'Pure RL'} | "
                f"{'Fast-Forward' if args_cli.fast else 'Real-Time 1.0x (30.0 Hz)'} | speed_scale={args_cli.speed_scale}"
            )
            print(f"[ONNX Verified]      {onnx_file} | Output shape: {onnx_out.shape}")
            print("=" * 80)

            hybrid_mgr = None
            if args_cli.hybrid_ik:
                from saps_rl.hybrid_ik_planner import HybridBasketDropManager

                hybrid_mgr = HybridBasketDropManager(
                    num_envs=raw_env.num_envs,
                    device=raw_env.device,
                    step_dt=raw_env.step_dt,
                    speed_scale=args_cli.speed_scale,
                )

            obs = vec_env.get_observations()
            dones = None
            step = 0
            step_dt = raw_env.step_dt
            max_steps = args_cli.steps if args_cli.headless else 10_000_000
            while step < max_steps:
                t_start = time.perf_counter()
                if not args_cli.headless:
                    if not any(v.is_running() and not v.is_closed for v in raw_env.sim.visualizers):
                        break
                if hybrid_mgr is not None:
                    mask, ext_arm, ext_grip = hybrid_mgr.update(raw_env, dones=dones)
                    raw_env.ext_override_mask = mask
                    raw_env.ext_arm_targets = ext_arm
                    raw_env.ext_grip_targets = ext_grip
                    if not args_cli.headless and step % 3 == 0:
                        hybrid_mgr.draw_trajectories_isaac_gui(raw_env)
                with torch.inference_mode():
                    actions = policy(obs)
                obs, _, dones, _ = vec_env.step(actions)
                step += 1

                if args_cli.debug_contact and step % args_cli.debug_every == 0:
                    print_contact_debug(raw_env, args_cli.debug_env, step)

                if not args_cli.headless and not args_cli.fast:
                    remain = step_dt - (time.perf_counter() - t_start)
                    if remain > 0.0:
                        time.sleep(remain)
        finally:
            env.close()


def print_contact_debug(raw_env, i: int, step: int) -> None:
    """Print pad contact forces for env i: net (all contacts) vs stone-filtered."""
    import torch

    with torch.inference_mode():
        line = [f"[contact] step={step:5d} env={i}"]
        for side in ("left", "right"):
            sensor = raw_env.scene[f"{side}_pad_contact"]
            # net_forces_w: [N, B, 3] total contact force on pad (stone + floor + anything)
            net = sensor.data.net_forces_w.torch[i, 0]
            # normal_force_matrix_w: [N, B, M, 3] force from filtered prims only (= Stone)
            stone = sensor.data.normal_force_matrix_w.torch[i, 0, 0]
            line.append(
                f"{side[0].upper()}: net={torch.linalg.norm(net).item():7.3f}N "
                f"stone={torch.linalg.norm(stone).item():7.3f}N"
            )
        q6 = raw_env._robot.data.joint_pos.torch[i, raw_env.grip_joint_ids]
        q_grip = q6[0].item()
        par_deg = abs((q6[0] + q6[1]).item()) * 57.2958
        grasped = int(raw_env.grasp_load_signal[i, 0].item() > 0.5)
        stone_z = (raw_env._stone.data.root_pos_w.torch[i, 2] - raw_env.scene.env_origins[i, 2]).item()
        line.append(f"q_grip={q_grip:+.3f}rad par={par_deg:4.1f}deg grasp={grasped} stone_z={stone_z * 1000:6.1f}mm")
        print(" | ".join(line))


if __name__ == "__main__":
    main()
