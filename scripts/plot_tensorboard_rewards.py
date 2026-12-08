"""Plot rollout/ep_rew_mean from TensorBoard event files beneath a directory."""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

label_mapping = {r"basic_1e6\PPO_1":"lr=3e-4 (Checkpoint A)",r"basic_1e6_cont\PPO_0":"lr=3e-4 (from Checkpoint A)", r"no_rand_action_10\PPO_0":"lr=5e-5 (from Checkpoint A)"}
TAG = "rollout/ep_rew_mean"


def collect_reward_series(log_dir: Path) -> dict[str, tuple[list[int], list[float]]]:
    """Load the requested scalar from every run directory beneath ``log_dir``."""
    log_dir = log_dir.resolve()
    event_files = sorted(log_dir.rglob("events.out.tfevents.*"))
    if not event_files:
        raise FileNotFoundError(f"No TensorBoard event files found under {log_dir}")

    run_points: dict[Path, dict[int, tuple[float, float]]] = {}
    for event_file in event_files:
        accumulator = EventAccumulator(str(event_file), size_guidance={"scalars": 0})
        accumulator.Reload()
        if TAG not in accumulator.Tags().get("scalars", []):
            continue

        points = run_points.setdefault(event_file.parent, {})
        for event in accumulator.Scalars(TAG):
            previous = points.get(event.step)
            if previous is None or event.wall_time >= previous[0]:
                points[event.step] = (event.wall_time, event.value)

    if not run_points:
        raise ValueError(f"No scalar tag {TAG!r} found under {log_dir}")

    series: dict[str, tuple[list[int], list[float]]] = {}
    for run_dir, points in sorted(run_points.items()):
        relative_run = run_dir.relative_to(log_dir)
        label = str(relative_run) if relative_run.parts else log_dir.name
        label = label_mapping[label]
        ordered = sorted(points.items())
        series[label] = (
            [step for step, _ in ordered],
            [value for _, (_, value) in ordered],
        )
    return series


def main() -> None:
    parser = argparse.ArgumentParser(
        description=f"Plot {TAG} from all TensorBoard runs beneath a directory."
    )
    parser.add_argument("log_dir", type=Path, help="Directory to search recursively")
    parser.add_argument(
        "--save",
        type=Path,
        help="Also save the plot to this image path (for example rewards.png)",
    )
    parser.add_argument(
        "--no-show",
        action="store_true",
        help="Save the plot without opening a window",
    )
    args = parser.parse_args()

    log_dir = args.log_dir.expanduser().resolve()
    if not log_dir.is_dir():
        parser.error(f"not a directory: {log_dir}")

    series = collect_reward_series(log_dir)
    figure, axis = plt.subplots(figsize=(10, 6))
    for label, (steps, rewards) in series.items():
        axis.plot(steps, rewards, label=label)

    axis.set(
        title=f"Effect of Learning Rate on Training",
        xlabel="Training steps",
        ylabel="Mean episode reward",
    )
    axis.grid(True, alpha=0.3)
    if len(series) > 1:
        axis.legend()
    figure.tight_layout()

    if args.save:
        save_path = args.save.expanduser()
        save_path.parent.mkdir(parents=True, exist_ok=True)
        figure.savefig(save_path, dpi=150)
        print(f"Saved plot to {save_path}")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
