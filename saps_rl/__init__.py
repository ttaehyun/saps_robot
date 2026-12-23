"""SAPS Robot Reinforcement Learning Package for Isaac Lab 3.0."""

from __future__ import annotations

import gymnasium as gym

if "Saps-Arm-Grasp-v0" not in gym.registry:
    gym.register(
        id="Saps-Arm-Grasp-v0",
        entry_point="saps_rl.saps_arm_grasp_env:SapsArmGraspEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": "saps_rl.saps_arm_grasp_env:SapsArmGraspEnvCfg",
            "rsl_rl_cfg_entry_point": "saps_rl.saps_ppo_cfg:SapsArmPPORunnerCfg",
        },
    )
