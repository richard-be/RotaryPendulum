"""Student implementation of PPO. See docs/assignment.md for the contract."""

from pathlib import Path

import gymnasium as gym
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.utils import FloatSchedule
from stable_baselines3.common.vec_env import SubprocVecEnv

from ..media import GifRecorder


class _RewardBreakdownCallback(BaseCallback):
    """Log completed-episode mean-per-step reward contributions."""

    def __init__(self):
        super().__init__()
        self._episode_sums = None
        self._episode_lengths = None

    def _on_step(self):
        infos = self.locals["infos"]
        dones = self.locals["dones"]
        if self._episode_sums is None:
            self._episode_sums = [dict() for _ in infos]
            self._episode_lengths = [0 for _ in infos]
        if len(infos) != len(self._episode_sums):
            raise RuntimeError("Reward logger environment count changed during training")

        for index, info in enumerate(infos):
            components = info.get("reward_components")
            if not isinstance(components, dict) or not components:
                raise RuntimeError("Environment step info is missing reward_components")
            for name, value in components.items():
                self._episode_sums[index][name] = (
                    self._episode_sums[index].get(name, 0.0) + float(value)
                )
            self._episode_lengths[index] += 1

            if dones[index]:
                episode_length = self._episode_lengths[index]
                if episode_length == 0:
                    raise RuntimeError("Completed episode has no reward samples")
                means = {
                    name: total / episode_length
                    for name, total in self._episode_sums[index].items()
                }
                for name, value in means.items():
                    self.logger.record_mean(f"reward/{name}_per_step", value)
                self.logger.record_mean(
                    "reward/total_per_step", sum(means.values())
                )
                self._episode_sums[index] = {}
                self._episode_lengths[index] = 0

        return True


def _save_checkpoint_and_gif(model, env_factory, output_dir, seed):
    step = model.num_timesteps
    stem = f"checkpoint_{step:09d}"
    model.save(str(Path(output_dir) / stem))

    env = env_factory()
    recorder = None
    try:
        obs, _ = env.reset(seed=seed + step)
        recorder = GifRecorder(env)
        recorder.capture()
        while True:
            action, _ = model.predict(obs, deterministic=True)
            obs, _, terminated, truncated, _ = env.step(action)
            recorder.capture()
            if terminated or truncated:
                break
    finally:
        try:
            if recorder is not None:
                recorder.save(Path(output_dir) / f"{stem}.gif")
        finally:
            env.close()


class Controller:
    def __init__(self, *, params_path, config, checkpoint):
        self.params_path = params_path
        self.config = config
        self.checkpoint_path = self._resolve_checkpoint(checkpoint)
        self.model = PPO.load(str(self.checkpoint_path))

    @staticmethod
    def _resolve_checkpoint(checkpoint):
        if checkpoint is None:
            raise ValueError("PPO requires --checkpoint")

        requested = Path(checkpoint).expanduser()
        candidates = [requested]
        if not requested.is_absolute():
            candidates.append(Path("runs/ppo/train") / requested)

        for candidate in candidates:
            if candidate.is_dir():
                policy = candidate / "policy.zip"
                if policy.is_file():
                    return policy
                raise FileNotFoundError(
                    f"No policy.zip checkpoint found in PPO run directory: {candidate}"
                )
            if candidate.is_file():
                return candidate
            with_zip = Path(f"{candidate}.zip")
            if with_zip.is_file():
                return with_zip

        searched = ", ".join(str(path) for path in candidates)
        raise FileNotFoundError(
            f"PPO checkpoint not found: {checkpoint} (searched {searched}, "
            "including .zip variants)"
        )

    def reset(self):
        # TODO: clear per-episode controller state.
        pass

    def act(self, observation):
        """Return one normalized acceleration in [-1, 1] from a (24,) observation."""
        action, _states = self.model.predict(observation, deterministic=True)
        if action < -1 or action > 1:
            raise ValueError("Action not in boundary")
        return action

def train(*, env_factory, config, output_dir, from_weight=None):
    """Train in simulation and save your checkpoint(s) beneath output_dir."""
    # TODO: implement training, checkpointing and learning-curve logging.
    #load config
    n_envs = int(config.get("n_envs", 8))
    seed = int(config.get("seed", 0))
    total_steps = int(config.get("total_steps", 25000))
    learning_rate = float(config.get("learning_rate", 0.0003))
    verbosity = int(config.get("verbosity", 0))
    checkpoint_steps = config.get("checkpoint_steps")
    if checkpoint_steps is not None:
        checkpoint_steps = int(checkpoint_steps)
        if checkpoint_steps <= 0:
            raise ValueError("checkpoint_steps must be a positive integer")

    # Parallel environments in cpu
    env = make_vec_env(env_factory, n_envs=n_envs, vec_env_cls=SubprocVecEnv, seed=seed)
    try:
        if from_weight is not None:
            model = PPO.load(
                str(f"runs/ppo/train/{from_weight}/policy.zip"),
                env=env,
                device="cpu",
                tensorboard_log=str(output_dir),
                verbose=verbosity,
            )
            model.learning_rate = learning_rate
            model.lr_schedule = FloatSchedule(learning_rate)
        else:
            model = PPO("MlpPolicy", env, device="cpu", tensorboard_log=output_dir, seed=seed, learning_rate=learning_rate, verbose=verbosity)

        reward_callback = _RewardBreakdownCallback()
        remaining_steps = total_steps
        while remaining_steps > 0:
            chunk_steps = (
                min(checkpoint_steps, remaining_steps)
                if checkpoint_steps is not None else remaining_steps
            )
            model.learn(
                total_timesteps=chunk_steps,
                reset_num_timesteps=False,
                callback=reward_callback,
            )
            remaining_steps -= chunk_steps
            if checkpoint_steps is not None:
                _save_checkpoint_and_gif(
                    model, env_factory, output_dir, seed
                )
        model.save(str(Path(output_dir) / "policy"))
    finally: 
        env.close()
