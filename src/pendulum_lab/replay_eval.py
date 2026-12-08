"""Compare PPO simulation rollouts initialized from hardware episode samples."""
import argparse
from pathlib import Path

import numpy as np

from .contracts import PARAMS, PROFILE, checked_action, observation_frame
from .controllers import load_controller
from .environment import make_env, true_state
from .evaluation import COLUMNS


def add_parser(subparsers):
    replay = subparsers.add_parser(
        "replay-eval",
        help="compare PPO simulation rollouts initialized from a hardware episode",
    )
    replay.add_argument("--hardware-episode", type=Path, required=True)
    replay.add_argument("--checkpoint", type=Path, required=True)
    replay.add_argument("--params", type=Path, default=PARAMS)
    replay.add_argument("--config", type=Path, default=Path("configs/ppo.json"))
    starts = replay.add_mutually_exclusive_group(required=True)
    starts.add_argument(
        "--indices", type=int, nargs="+",
        help="zero-based rows in the hardware episode NPZ",
    )
    starts.add_argument(
        "--times", type=float, nargs="+",
        help="hardware run times in seconds; each selects the nearest row",
    )
    replay.add_argument("--steps", type=int, default=50)
    replay.add_argument("--output", type=Path, required=True)
    replay.set_defaults(func=run_replay_eval)
    return replay


def _read_hardware_samples(path):
    with np.load(path, allow_pickle=False) as archive:
        if "samples" not in archive or "columns" not in archive:
            raise ValueError("Hardware episode NPZ must contain samples and columns")
        samples = np.asarray(archive["samples"], dtype=float)
        columns = [str(column) for column in archive["columns"].tolist()]

    if samples.ndim != 2 or samples.shape[1] != len(columns):
        raise ValueError("Hardware samples shape does not match its columns")
    if columns != COLUMNS:
        raise ValueError(
            f"Expected episode columns {COLUMNS}, got {columns}"
        )
    if not len(samples) or not np.isfinite(samples).all():
        raise ValueError("Hardware episode must contain finite samples")
    if np.any(np.diff(samples[:, 0]) < 0):
        raise ValueError("Hardware sample times must be non-decreasing")
    if np.any(np.abs(samples[:, 5]) > 1):
        raise ValueError("Hardware normalized actions must be in [-1, 1]")
    return samples


def _resolve_start_indices(samples, indices, times):
    if indices is not None:
        starts = list(indices)
    else:
        if any(not np.isfinite(value) for value in times):
            raise ValueError("Start times must be finite")
        if any(
            value < samples[0, 0] or value > samples[-1, 0]
            for value in times
        ):
            raise ValueError(
                f"Start times must be within [{samples[0, 0]:.6f}, "
                f"{samples[-1, 0]:.6f}] seconds"
            )
        starts = [
            int(np.argmin(np.abs(samples[:, 0] - value)))
            for value in times
        ]
    if not starts:
        raise ValueError("At least one start point is required")
    if any(index < 0 or index >= len(samples) for index in starts):
        raise ValueError(
            f"Start indices must be between 0 and {len(samples) - 1}"
        )
    if len(set(starts)) != len(starts):
        raise ValueError("Start points must be unique")
    return starts


def _hardware_observation_history(samples, index):
    history = []
    first_index = max(0, index - PROFILE.history + 1)
    for sample_index in range(first_index, index + 1):
        row = samples[sample_index]
        previous_action = 0.0 if sample_index == 0 else samples[sample_index - 1, 5]
        state = row[1:5]
        history.append(observation_frame(state, previous_action))
    history = [history[0].copy()] * (PROFILE.history - len(history)) + history
    return np.concatenate(history)


def _initialize_simulation(env, samples, index):
    row = samples[index]
    arm, theta, arm_vel, pen_vel = row[1:5]
    plant = env.unwrapped
    plant.data.qpos[plant._motor_qpos_addr] = arm
    plant.data.qpos[plant._pen_qpos_addr] = theta + np.pi
    plant.data.qvel[plant._motor_qvel_addr] = arm_vel
    plant.data.qvel[plant._pen_qvel_addr] = pen_vel

    import mujoco

    mujoco.mj_forward(plant.model, plant.data)
    plant.set_actuator_state(arm, planner_velocity_rad_s=arm_vel)
    plant.seed_measurement_ring()
    plant._prev_action = 0.0 if index == 0 else float(samples[index - 1, 5])
    plant._prev_motor_vel = arm_vel
    plant._obs_history.clear()
    plant._obs_history.extend(
        _hardware_observation_history(samples, index).reshape(
            PROFILE.history, 6
        )
    )
    plant._step_count = 0
    plant._spin_last_phi = float(plant.data.qpos[plant._pen_qpos_addr])
    plant._spin_travel_rad = 0.0
    plant._spin_termination_travel_rad = 0.0
    plant._spin_catch_ticks = 0
    plant._spin_caught = False
    return np.concatenate(plant._obs_history)


def _plot_comparison(hardware, simulation, output_path, title):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    panels = (
        ("arm_rad", "Arm position (rad)"),
        ("theta_rad", "Pendulum upright error (rad)"),
        ("arm_vel_rad_s", "Arm velocity (rad/s)"),
        ("pen_vel_rad_s", "Pendulum velocity (rad/s)"),
        ("action", "Normalized action"),
    )
    columns = {name: index for index, name in enumerate(COLUMNS)}
    fig, axes = plt.subplots(len(panels), 1, figsize=(10, 12), sharex=True)
    for axis, (name, label) in zip(axes, panels):
        column = columns[name]
        axis.plot(
            hardware[:, 0], hardware[:, column], label="hardware",
            linewidth=1.2,
        )
        axis.plot(
            simulation[:, 0], simulation[:, column], label="simulation",
            linewidth=1.2,
        )
        axis.set_ylabel(label)
        axis.grid(True, alpha=0.3)
    axes[0].legend()
    axes[-1].set_xlabel("Time since selected start (s)")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(output_path, dpi=140)
    plt.close(fig)


def run_replay_eval(args):
    if not 1 <= args.steps <= round(60 * PROFILE.hz):
        raise ValueError(f"steps must be in [1, {round(60 * PROFILE.hz)}]")
    samples = _read_hardware_samples(args.hardware_episode)
    starts = _resolve_start_indices(samples, args.indices, args.times)
    if args.output.exists():
        if not args.output.is_dir() or any(args.output.iterdir()):
            raise FileExistsError(f"Output directory is not empty: {args.output}")
    else:
        args.output.mkdir(parents=True, exist_ok=True)

    controller = load_controller("ppo", args.params, args.config, args.checkpoint)
    for index in starts:
        env = make_env(
            args.params,
            duration=60.0,
            start="hanging",
            terminate_on_spin_loop=False,
        )
        try:
            env.reset(seed=0)
            observation = _initialize_simulation(env, samples, index)
            controller.reset()
            simulation_rows = [[0.0, *true_state(env), np.nan]]
            end = min(index + args.steps + 1, len(samples))
            hardware_rows = samples[index:end].copy()
            hardware_rows[:, 0] -= samples[index, 0]
            for step in range(args.steps):
                action = checked_action(controller.act(observation))
                simulation_rows[-1][-1] = action
                observation, _, terminated, truncated, _ = env.step(
                    np.array([action], dtype=np.float32)
                )
                simulation_rows.append([
                    (step + 1) * PROFILE.dt,
                    *true_state(env),
                    np.nan,
                ])
                if terminated or truncated:
                    break
        finally:
            env.close()

        simulation = np.asarray(simulation_rows, dtype=float)
        stem = f"sample_{index:06d}"
        data_path = args.output / f"{stem}.npz"
        np.savez_compressed(
            data_path,
            hardware_samples=hardware_rows,
            simulation_samples=simulation,
            columns=np.asarray(COLUMNS),
            start_index=index,
            start_time_s=float(samples[index, 0]),
        )
        plot_path = args.output / f"{stem}.png"
        _plot_comparison(
            hardware_rows,
            simulation,
            plot_path,
            f"PPO hardware-seeded rollout at sample {index} "
            f"(t={samples[index, 0]:.3f} s)",
        )
        print(f"Saved {data_path} and {plot_path}")
    return 0
