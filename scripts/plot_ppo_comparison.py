"""Plot a nominal PPO simulation beside a recorded PPO hardware episode."""
import argparse
import json
from pathlib import Path

import numpy as np

from ..src.pendulum_lab.contracts import PARAMS, PROFILE, checked_action
from ..src.pendulum_lab.controllers import load_controller
from ..src.pendulum_lab.environment import make_env, true_state
from ..src.pendulum_lab.evaluation import COLUMNS


DURATION_S = 15.0
SIM_COLOR = "tab:blue"
HARDWARE_COLOR = "tab:orange"


def _read_hardware_episode(path):
    with np.load(path, allow_pickle=False) as archive:
        if "samples" not in archive or "columns" not in archive:
            raise ValueError("Hardware NPZ must contain samples and columns")
        samples = np.asarray(archive["samples"], dtype=float)
        columns = [str(column) for column in archive["columns"].tolist()]

    if columns != COLUMNS:
        raise ValueError(f"Expected hardware columns {COLUMNS}, got {columns}")
    if samples.ndim != 2 or samples.shape[1] != len(COLUMNS) or len(samples) < 2:
        raise ValueError("Hardware samples must be a non-empty 2-D episode array")
    if not np.isfinite(samples).all():
        raise ValueError("Hardware episode contains non-finite samples")
    if np.any(np.diff(samples[:, 0]) < 0):
        raise ValueError("Hardware sample times must be non-decreasing")
    if samples[0, 0] < 0 or samples[-1, 0] > DURATION_S + PROFILE.dt:
        raise ValueError(f"Hardware sample times must be within 0–{DURATION_S:g} s")
    if np.any(np.abs(samples[:, 5]) > 1):
        raise ValueError("Hardware normalized actions must be in [-1, 1]")
    return samples


def _simulate(controller, params_path, config_path, seed):
    config = json.loads(config_path.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise ValueError("PPO config must contain a JSON object")

    env = make_env(
        params_path,
        duration=DURATION_S,
        start="hanging",
        terminate_on_spin_loop=config.get("terminate_on_spin_loop", True),
    )
    try:
        observation, _ = env.reset(seed=seed)
        controller.reset()
        state_rows = [[0.0, *true_state(env)]]
        action_times = []
        accelerations = []

        for _ in range(round(DURATION_S * PROFILE.hz)):
            action = checked_action(controller.act(observation))
            observation, _, terminated, truncated, info = env.step(
                np.array([action], dtype=np.float32)
            )
            sample_time = float(info["sim_time_s"])
            state_rows.append([sample_time, *true_state(env)])
            action_times.append(sample_time)
            accelerations.append(action * PROFILE.max_accel)
            if terminated or truncated:
                break

        return (
            np.asarray(state_rows, dtype=float),
            np.asarray(action_times, dtype=float),
            np.asarray(accelerations, dtype=float),
        )
    finally:
        env.close()


def _plot(hardware, simulation, sim_action_times, sim_accelerations, output):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    hardware_times = hardware[:, 0]
    window_end = min(DURATION_S, float(hardware_times[-1]))
    window_start = max(0.0, window_end - 10.0)
    if window_end <= window_start:
        raise ValueError("Hardware recording is too short to plot a final time window")

    figure, axes = plt.subplots(
        3, 2, figsize=(13, 8), sharex="col", squeeze=False
    )
    plots = (
        (
            "Pendulum angle (deg)",
            np.degrees(simulation[:, 2]),
            np.degrees(hardware[:, 2]),
            simulation[:, 0],
            hardware_times,
        ),
        (
            "Arm angle (deg)",
            np.degrees(simulation[:, 1]),
            np.degrees(hardware[:, 1]),
            simulation[:, 0],
            hardware_times,
        ),
        (
            "arm acceleration (rad/s²)",
            sim_accelerations,
            hardware[:, 5] * PROFILE.max_accel,
            sim_action_times,
            hardware_times,
        ),
    )

    windows = ((0.0, DURATION_S), (window_start, window_end))
    for row, (
        label,
        sim_values,
        hardware_values,
        sim_times,
        hw_times,
    ) in enumerate(plots):
        drawstyle = "steps-post" if row == 2 else "default"
        for column, (start, end) in enumerate(windows):
            axis = axes[row, column]
            axis.plot(
                sim_times, sim_values, color=SIM_COLOR, label="Simulation",
                linewidth=1.2, drawstyle=drawstyle,
            )
            axis.plot(
                hw_times, hardware_values, color=HARDWARE_COLOR, label="Hardware",
                linewidth=1.2, drawstyle=drawstyle,
            )
            axis.set_xlim(start, end)
            visible_values = []
            for times, values in ((sim_times, sim_values), (hw_times, hardware_values)):
                visible = (times >= start) & (times <= end) & np.isfinite(values)
                visible_values.extend(values[visible])
            if visible_values:
                lower = float(np.min(visible_values))
                upper = float(np.max(visible_values))
                margin = (upper - lower) * 0.05
                if margin == 0:
                    margin = max(abs(lower) * 0.05, 1.0)
                axis.set_ylim(lower - margin, upper + margin)
            axis.set_ylabel(label)
            axis.grid(True, alpha=0.3)
            if row == 0:
                axis.legend(loc="best")

    axes[0, 0].set_title("Full task")
    axes[0, 1].set_title(f"Final {window_end - window_start:g} s")
    axes[-1, 0].set_xlabel("Time from task start (s)")
    axes[-1, 1].set_xlabel("Time from task start (s)")
    figure.suptitle("PPO Sim to Real Comparison", fontsize=16, y=0.99)
    figure.tight_layout(rect=(0, 0, 1, 0.99), pad=1.1)
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=160)
    plt.close(figure)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Plot a nominal 15 s PPO simulation against a hardware episode."
    )
    parser.add_argument("--hardware-npz", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--params", type=Path, default=PARAMS)
    parser.add_argument("--config", type=Path, default=Path("configs/ppo.json"))
    parser.add_argument("--output", type=Path, default=Path("ppo_comparison.png"))
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args(argv)

    hardware = _read_hardware_episode(args.hardware_npz)
    controller = load_controller("ppo", args.params, args.config, args.checkpoint)
    simulation, sim_action_times, sim_accelerations = _simulate(
        controller, args.params, args.config, args.seed
    )
    if simulation[-1, 0] < DURATION_S - PROFILE.dt:
        print(
            f"Warning: simulation ended at {simulation[-1, 0]:.2f} s, "
            f"before {DURATION_S:g} s."
        )

    _plot(hardware, simulation, sim_action_times, sim_accelerations, args.output)
    print(f"Saved comparison plot to {args.output}")


if __name__ == "__main__":
    main()
