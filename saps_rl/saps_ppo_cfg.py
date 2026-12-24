"""RSL-RL PPO Configuration (MLP [256, 128, 64]) for SAPS 6-DOF Arm Autonomous Grasping."""

from __future__ import annotations

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg


@configclass
class SapsArmPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env: int = 48
    max_iterations: int = 1200
    save_interval: int = 100
    experiment_name: str = "saps_arm_grasp"
    clip_actions: float = 5.0
    obs_groups: dict[str, list[str]] = {"actor": ["policy"], "critic": ["policy"]}

    actor = RslRlMLPModelCfg(
        hidden_dims=[256, 128, 64],
        activation="elu",
        obs_normalization=True,
        distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(
            init_std=0.45,
            std_type="scalar",
            std_range=(0.08, 0.20),
        ),
    )
    critic = RslRlMLPModelCfg(
        hidden_dims=[256, 128, 64],
        activation="elu",
        obs_normalization=True,
    )
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=5e-4,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=3.0e-4,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.010,
        max_grad_norm=1.0,
    )
