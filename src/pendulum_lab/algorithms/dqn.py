"""Student implementation of DQN. See docs/assignment.md for the contract."""

import json
from pathlib import Path
import random
import time
import warnings


import gymnasium as gym
import numpy as np
import torch

import stable_baselines3
from stable_baselines3 import DQN
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.callbacks import BaseCallback, EvalCallback

from pendulum_lab.contracts import PROFILE
from pendulum_lab.contracts import manifest
from pendulum_lab.contracts import checked_action
from pendulum_lab.environment import make_env, true_state
from pendulum_lab.evaluation import summarize

class DiscreteActions(gym.ActionWrapper):
    """Maps DQN's action index to a normalized acceleration."""

    def __init__(self, env, actions):
        super().__init__(env)
        self.actions = np.asarray(actions, dtype=float)
        self.action_space = gym.spaces.Discrete(len(actions))

    def action(self, index):
        return np.array([self.actions[int(index)]], dtype=np.float32)

class SaveAfterEval(BaseCallback):
    """Save a checkpoint after every evaluation"""

    def __init__(self, output_dir):
        super().__init__()
        self.checkpoint_dir = output_dir / "checkpoints"

    def _on_step(self):
        self.checkpoint_dir.mkdir(exist_ok=True)
        self.model.save(self.checkpoint_dir / f"checkpoint_{self.num_timesteps:09d}")
        return True

class Controller:
    def __init__(self, *, params_path, config, checkpoint=None):
        self.params_path = params_path
        self.config = config

        if checkpoint is None:
            raise ValueError("DQN needs --checkpoint")

        model_path = Path(checkpoint)
        if model_path.is_dir():
            model_path = model_path / "model.zip"

        metadata = json.loads(model_path.with_suffix(".meta.json").read_text())
        self._validate(metadata)
        self.actions = np.array(metadata["action_mapping"], dtype=np.float32)
        self.model = DQN.load(str(model_path), device="cpu")

    def _validate(self, metadata):
        """Refuse checkpoints that do not match this lab interface."""
        if metadata["algorithm"] != "dqn":
            raise ValueError(f"Checkpoint is {metadata['algorithm']}, not dqn")
        if metadata["obs_dim"] != PROFILE.obs_dim:       
            raise ValueError("Checkpoint observation size does not match the lab profile")
        expected = manifest(self.params_path)
        if metadata["contract"]["profile"] != expected["profile"]:
            raise ValueError("Checkpoint was trained for a different lab profile")
        if metadata["contract"]["params_sha256"] != expected["params_sha256"]:
            warnings.warn("Checkpoint was trained with different rig parameters than --params")


    def reset(self):
        """Not used with DQN"""
        pass

    def act(self, observation):
        """Return one normalized acceleration in [-1, 1] from a (24,) observation."""
        obs = np.asarray(observation, dtype=np.float32)
        if obs.shape != (PROFILE.obs_dim, ):
            raise ValueError(f"Expected observation shape ({PROFILE.obs_dim},), got {obs.shape}")
        index, _ = self.model.predict(obs, deterministic=True)
        return float(self.actions[index])

def _save_metadata(output_dir, config, actions, training_time_s):
    """Store what is needed to reload and validate the checkpoint."""
    run_info = json.loads((output_dir / "run.json").read_text())
    metadata = {
        "algorithm": "dqn",
        "obs_dim": PROFILE.obs_dim,
        "action_mapping": actions.tolist(),
        "contract": run_info["contract"],
        "dependencies": {
            "torch": torch.__version__,
            "stable_baselines3": stable_baselines3.__version__,
            "gymnasium": gym.__version__,
            "numpy": np.__version__,
        },
        "config": config,
        "training_time_s": training_time_s,
    }
    text = json.dumps(metadata, indent=2) + "\n"

    # creates metadata file for all the saved checkpoints
    checkpoints = sorted((output_dir / "checkpoints").glob("*.zip"))
    for path in [output_dir / "model.zip", output_dir / "best_model.zip", *checkpoints]:
        if path.is_file():
            path.with_suffix(".meta.json").write_text(text)

# ---- Chossing the best checkpoint ----

# "pendelum-lab sim" for one episode
def _run_episode(controller, params, *, start, seed, duration=15.0, spin_loop=False, domain_randomization=None):
    """Play one deterministic episode and return summary"""
    env = make_env(params, duration=duration, start=start, terminate_on_spin_loop=spin_loop,
                   domain_randomization=domain_randomization)
    rows = []
    reason = "duration"
    try:
        obs, _ = env.reset(seed=seed)
        controller.reset()
        for tick in range(round(duration * PROFILE.hz)):
            action = checked_action(controller.act(obs))
            obs, _, terminated, truncated, info = env.step(np.array([action], dtype=np.float32))
            rows.append([(tick + 1) * PROFILE.dt, *true_state(env), action])
            if terminated:
                reason = "arm_guard" if info.get("lab_guard") else "terminated"
                break
            if truncated:
                break
    finally:
        env.close()
    summary = summarize(rows, reason, duration)
    last = np.asarray(rows[-400:])
    summary["held_to_end"] = reason == "duration" and bool(
        ((np.abs(last[:, 2]) <= np.radians(15)) & (np.abs(last[:, 4]) <= 4)).all()
    )
    return summary

def _evaluate_checkpoint(checkpoint, params, *, upright_episodes=20, seed=2000,
                         domain_randomization=None, random_rigs=12):
    """Run tests on one checkpoint"""
    controller = Controller(params_path=Path(params), config={}, checkpoint=checkpoint)
    hanging = _run_episode(controller, params, start="hanging", seed=seed)
    hanging_spin = _run_episode(controller, params, start="hanging", seed=seed, spin_loop=True)
    hanging_30s = _run_episode(controller, params, start="hanging", seed=seed, duration=30)
    upright = [
        _run_episode(controller, params, start="upright", seed=seed + i)
        for i in range(upright_episodes)
    ]
    result = {
        "checkpoint": str(checkpoint),
        "hanging_success": hanging["success"],
        "hanging_max_arm_deg": round(hanging["max_arm_deg"], 1),
        "spin_loop_success": hanging_spin["success"],
        "hanging_30s_success": hanging_30s["success"],
        "upright_success": sum(e["success"] for e in upright),
        "upright_episodes": upright_episodes,
    }
    if domain_randomization:
        rig_randomization = dict(domain_randomization, envs_per_worker=2)
        rigs = [
            _run_episode(controller, params, start="hanging", seed=seed + 100 + i,
                         domain_randomization=rig_randomization)
            for i in range(random_rigs)
        ]
        result["random_rig_success"] = sum(r["held_to_end"] for r in rigs)
        result["random_rig_max_arm_deg"] = round(max(r["max_arm_deg"] for r in rigs), 1)
    return result


def select_checkpoints(run_dir, params, *, min_reward=15000.0, upright_episodes=20, seed=2000,
                       domain_randomization=None):
    """Test promising checkpoints of one training run and rank them"""
    run_dir = Path(run_dir)
    evaluations = np.load(run_dir / "evaluations.npz")
    candidates = [
        int(step)
        for step, rewards in zip(evaluations["timesteps"], evaluations["results"])
        if (rewards > min_reward).sum() >= len(rewards) - 1
    ]
    print(f"{len(candidates)} candidate checkpoints: {candidates}")

    results = []
    for step in candidates:
        path = run_dir / "checkpoints" / f"checkpoint_{step:09d}.zip"
        if not path.is_file():
            continue
        result = _evaluate_checkpoint(path, params, upright_episodes=upright_episodes, seed=seed,
                                      domain_randomization=domain_randomization)
        print(result)
        results.append(result)

    # Best first
    results.sort(key=lambda r: (
        r["hanging_success"],
        r.get("random_rig_success", 0),
        r["hanging_30s_success"],
        r["spin_loop_success"],
        r["upright_success"],
        -r["hanging_max_arm_deg"],
    ), reverse=True)
    (run_dir / "selection.json").write_text(json.dumps(results, indent=2) + "\n")
    return results


# ----------------------------------------

def _check_init_checkpoint(path, actions):
    """Finetunning only from a DQN checkpoint with the same action mapping"""
    metadata = json.loads(Path(path).with_suffix(".meta.json").read_text())
    if metadata["algorithm"] != "dqn" or not np.allclose(metadata["action_mapping"], actions):
        raise ValueError(f"{path} is not a DQN checkpoint with the same actions")

def _linear_schedule(start, end):
    """Learning rate decreasing linearly from start to end of the training."""
    return lambda progress_remaining: end + (start - end) * progress_remaining


def train(*, env_factory, config, output_dir):
    """Train in simulation and save your checkpoint(s) beneath output_dir."""
    output_dir = Path(output_dir)

    # Training settings (from dqn.json)
    seed = int(config.get("seed", 0))
    total_steps = int(config.get("total_steps", 10000))
    n_actions = int(config.get("n_actions", 11))
    action_values = config.get("action_values")
    if action_values is None:
        actions = np.linspace(-1, 1, n_actions)
    else:
        actions = np.asarray(action_values, dtype=float)
    if actions.min() < -1 or actions.max() > 1:
        raise ValueError("action_values must lie in [-1, 1]")


    gamma = float(config.get("gamma", 0.995))
    learning_rate = float(config.get("learning_rate", 0.0001))
    batch_size = int(config.get("batch_size", 128))
    buffer_size = int(config.get("buffer_size", 200000))
    learning_starts = int(config.get("learning_starts", 1000))
    train_freq = int(config.get("train_freq", 4))
    gradient_steps = int(config.get("gradient_steps", 1))
    target_update_interval = int(config.get("target_update_interval", 5000))
    exploration_fraction = float(config.get("exploration_fraction", 0.2))
    exploration_final_eps = float(config.get("exploration_final_eps", 0.05))
    exploration_initial_eps = float(config.get("exploration_initial_eps", 1.0))
    net_arch = list(config.get("net_arch", [256, 256]))

    verbose = int(config.get("verbosity", 1))
    init_checkpoint = config.get("init_checkpoint")

    eval_freq = int(config.get("eval_freq", 5000))
    n_eval_episodes = int(config.get("n_eval_episodes", 5))

    learning_rate_end = config.get("learning_rate_end")
    if learning_rate_end is not None:
        learning_rate = _linear_schedule(learning_rate, float(learning_rate_end))

    # Seeding
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)

    # Environment with added discrete-action wrapper
    env = DiscreteActions(env_factory(), actions)

    # Second environment for evaluation.
    eval_env = Monitor(DiscreteActions(env_factory(), actions))
    eval_env.reset(seed=seed + 1000)

    try:
        model = DQN(
            "MlpPolicy",
            env,
            learning_rate=learning_rate,
            gamma=gamma,
            batch_size=batch_size,
            buffer_size=buffer_size, 
            learning_starts=learning_starts,
            train_freq=train_freq,
            gradient_steps=gradient_steps,
            target_update_interval=target_update_interval, 
            exploration_fraction=exploration_fraction,
            exploration_final_eps=exploration_final_eps,
            exploration_initial_eps=exploration_initial_eps,


            policy_kwargs={"net_arch": net_arch},
            tensorboard_log=str(output_dir),
            verbose=verbose,
            seed=seed,
            device="cpu",
        )

        if init_checkpoint:
            _check_init_checkpoint(init_checkpoint, env.actions)
            model.set_parameters(init_checkpoint, device="cpu")

        eval_callback = EvalCallback(
            eval_env,
            best_model_save_path=str(output_dir),
            log_path=str(output_dir),
            eval_freq=eval_freq,
            n_eval_episodes=n_eval_episodes,
            deterministic=True,
            callback_after_eval=SaveAfterEval(output_dir)
        )

        start_time = time.time()
        model.learn(total_timesteps=total_steps, callback=eval_callback)
        training_time_s = time.time() - start_time
        model.save(output_dir / "model")
        _save_metadata(output_dir, config, env.actions, training_time_s)

    finally:
        env.close()
        eval_env.close()

if __name__ == "__main__":
    import sys

    ranking = select_checkpoints(sys.argv[1], sys.argv[2])
    print("\nBest checkpoint:", ranking[0] if ranking else "no candidates")

