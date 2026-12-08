"""Minimal SAC implementation. See docs/assignment.md for the contract."""

import json
from pathlib import Path

import gymnasium as gym
import numpy as np
import torch
import stable_baselines3
from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import EvalCallback
from stable_baselines3.common.monitor import Monitor

from pendulum_lab.contracts import PARAMS, PROFILE, checked_action, manifest


class Controller:
    def __init__(self, *, params_path, config, checkpoint=None):
        config = config or {}
        if checkpoint is None:
            raise ValueError("SAC needs a trained checkpoint")
        # One CPU thread keeps each 50 Hz tick fast and jitter-free.
        torch.set_num_threads(int(config.get("torch_threads", 1)))
        self.model = SAC.load(str(checkpoint), device="cpu")
        self.model.policy.set_training_mode(False)
        # Warm up once so the first timed tick is not the slow one.
        self.model.predict(np.zeros(PROFILE.obs_dim, dtype=np.float32),
                           deterministic=True)

    def reset(self):
        pass

    def act(self, observation):
        obs = np.asarray(observation, dtype=np.float32)
        if obs.shape != (PROFILE.obs_dim,):
            raise ValueError(f"Expected observation of shape ({PROFILE.obs_dim},)")
        action, _ = self.model.predict(obs, deterministic=True)
        return checked_action(action)


def train(*, env_factory, config, output_dir):
    """Train SAC from scratch; save sac_model.zip, best_model.zip and metadata."""
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    seed = int(config.get("seed", 42))
    total_timesteps = int(config.get("total_timesteps", 600_000))
    torch.manual_seed(seed)

    train_env = Monitor(env_factory())
    train_env.reset(seed=seed)
    eval_env = Monitor(env_factory())
    eval_env.reset(seed=seed + 1000)

    model = SAC(
        "MlpPolicy",
        train_env,
        seed=seed,
        device=config.get("device", "auto"),
        learning_rate=float(config.get("learning_rate", 3e-4)),
        buffer_size=int(config.get("buffer_size", 1_000_000)),
        batch_size=int(config.get("batch_size", 256)),
        gamma=float(config.get("gamma", 0.99)),
        tau=float(config.get("tau", 0.005)),
        learning_starts=int(config.get("learning_starts", 1000)),
        train_freq=config.get("train_freq", 1),
        gradient_steps=int(config.get("gradient_steps", 1)),
        ent_coef=config.get("ent_coef", "auto"),
        policy_kwargs={"net_arch": config.get("net_arch", [256, 256])},
        verbose=int(config.get("verbose", 1)),
    )

    model.learn(
        total_timesteps=total_timesteps,
        callback=EvalCallback(
            eval_env,
            best_model_save_path=str(output_dir),
            log_path=str(output_dir),
            eval_freq=int(config.get("eval_freq", 10_000)),
            n_eval_episodes=int(config.get("n_eval_episodes", 8)),
            deterministic=True,
        ),
        progress_bar=False,
    )

    model.save(str(output_dir / "sac_model.zip"))

    params_path = Path(config.get("params_path") or PARAMS)
    metadata = {
        "algorithm": "sac",
        "action_mode": "accel",
        "obs_dim": PROFILE.obs_dim,
        "contract": manifest(params_path) if params_path.is_file() else None,
        "dependencies": {
            "torch": torch.__version__,
            "stable_baselines3": stable_baselines3.__version__,
            "gymnasium": gym.__version__,
            "numpy": np.__version__,
        },
        "hyperparameters": {
            "seed": seed,
            "total_timesteps": total_timesteps,
            "learning_rate": float(config.get("learning_rate", 3e-4)),
            "net_arch": config.get("net_arch", [256, 256]),
        },
    }
    (output_dir / "sac_model.meta.json").write_text(json.dumps(metadata, indent=2) + "\n")

    train_env.close()
    eval_env.close()
    return str(output_dir / "sac_model.zip")
