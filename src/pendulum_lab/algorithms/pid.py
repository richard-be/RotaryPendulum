"""Student implementation of PID. See docs/assignment.md for the contract.

Balancing (the graded part), near upright:

    u = -(kp*theta + ki*integral(theta) + kd*theta')    pendulum loop
        + (ka*arm + kad*arm')                           arm loop, note the PLUS sign

The arm loop is needed because PID on theta alone lets the arm drift into the
100 degree limit. Its "wrong-way" sign is correct: to bring the arm back, the
controller first tilts the pendulum toward the center.

Swing-up (extra logic, not PID): the SwingUp class below, copied 1:1 from lqr.py
so all classical controllers use the same swing-up.
"""
import math

import numpy as np

from pendulum_lab.contracts import PROFILE, state_from_obs
from pendulum_lab.plant.pendulum_env import GRAVITY, PendulumParams


class Controller:
    def __init__(self, *, params_path, config, checkpoint=None):
        self.params_path = params_path
        self.config = config or {}
        c = self.config
        # Pendulum loop. kp must exceed mgd/(J * mrd/J) ~ 151 to beat gravity.
        self.kp = c.get("kp", 537.95)
        self.ki = c.get("ki", 0.0)
        self.kd = c.get("kd", 39.09)
        # Arm loop.
        self.ka = c.get("ka", 18.86)
        self.kad = c.get("kad", 16.67)
        # Anti-windup: limit on the integral of theta (rad*s).
        self.i_max = c.get("i_max", 0.2)
        # Swing-up and handover: same SwingUp as LQR, iLQR and MPC (copied from lqr.py).
        self.swing = SwingUp(params_path, c)
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.balancing = False

    def act(self, observation):
        """Return one normalized acceleration in [-1, 1] from a (24,) observation."""
        arm, theta, arm_vel, pen_vel = state_from_obs(observation)

        was_balancing = self.balancing
        self.balancing = self.swing.should_balance(theta, pen_vel, self.balancing)
        if self.balancing and not was_balancing:
            self.integral = 0.0                      # fresh start at every handover

        if self.balancing:
            self.integral = float(np.clip(self.integral + theta * PROFILE.dt,
                                          -self.i_max, self.i_max))
            u = (-(self.kp * theta + self.ki * self.integral + self.kd * pen_vel)
                 + (self.ka * arm + self.kad * arm_vel))      # rad/s^2
        else:
            u = self.swing.command(arm, theta, arm_vel, pen_vel)
        return float(np.clip(u / PROFILE.max_accel, -1.0, 1.0))

# ---------------------------------------------------------------------------
# Swing-up (extra logic, not PID). Self-contained so the same block can be
# copied into the other classical controllers.
#
# Energy relative to upright: E = 1/2 J theta'^2 + m g d (cos(theta) - 1)
#   E = 0 upright at rest, E = -2 m g d hanging at rest.
# The arm's acceleration u pushes the pendulum with power m r d cos(theta) theta' u,
# so pushing u along cos(theta)*theta' adds energy, against it removes energy.
# ---------------------------------------------------------------------------
class SwingUp:
    G = 9.81

    def __init__(self, params_path, config):
        p = PendulumParams.load(params_path)
        self.m, self.d, self.J = p.pendulum_mass_kg, p.pendulum_com_m, p.pendulum_inertia_kg_m2
        self.pump = config.get("pump_accel", 30.0)            # rad/s^2 used for pumping
        # Full pumping far from the target energy, proportionally less close to it:
        # gain 10 means full strength until within 10% (of 2mgd) of the target.
        self.pump_gain = config.get("pump_gain", 10.0)
        self.margin = config.get("energy_margin", 0.03)       # aim 3% (of 2mgd) above upright
        self.center_kp = config.get("center_kp", 10.0)        # pulls the arm back to 0
        self.center_kd = config.get("center_kd", 4.0)
        self.catch = math.radians(config.get("catch_deg", 20.0))      # hand over inside this
        self.release = math.radians(config.get("release_deg", 45.0))  # give back outside this

    def energy(self, theta, pen_vel):
        return 0.5 * self.J * pen_vel**2 + self.m * self.G * self.d * (math.cos(theta) - 1.0)

    def should_balance(self, theta, pen_vel, balancing):
        """Hand over near upright while still moving toward it; give back if it falls."""
        if balancing:
            return abs(theta) < self.release
        return abs(theta) < self.catch and theta * pen_vel < 0

    def command(self, arm, theta, arm_vel, pen_vel):
        """Arm acceleration (rad/s^2) that pumps energy toward the upright level."""
        target = self.margin * 2.0 * self.m * self.G * self.d
        missing = target - self.energy(theta, pen_vel)        # > 0: add energy
        direction = math.cos(theta) * pen_vel
        if abs(direction) < 0.05:                             # hanging still: first kick
            direction = 1.0
        strength = float(np.clip(self.pump_gain * missing / (2.0 * self.m * self.G * self.d), -1.0, 1.0))
        u = self.pump * strength * math.copysign(1.0, direction)
        return u - self.center_kp * arm - self.center_kd * arm_vel


# ---------------------------------------------------------------------------
# Gain tuning: random search with physically informed ranges.
# Run:  python -m pendulum_lab.algorithms.pid --params configs/my_rig.json
#
# Instead of drawing kp/kd directly, we draw a speed omega and a damping zeta
# and turn them into gains with the linear model  theta'' = a*theta + b*u:
#     kp = (omega^2 + a) / b        kd = 2*zeta*omega / b
# so every candidate beats gravity. ka/kad (arm loop) are drawn directly.
# ---------------------------------------------------------------------------
def gains_from_poles(omega, zeta, params_path):
    from pendulum_lab.plant.pendulum_env import ARM_LENGTH_M
    p = PendulumParams.load(params_path)
    a = p.pendulum_mass_kg * GRAVITY * p.pendulum_com_m / p.pendulum_inertia_kg_m2
    b = p.pendulum_mass_kg * ARM_LENGTH_M * p.pendulum_com_m / p.pendulum_inertia_kg_m2
    return (omega**2 + a) / b, 2.0 * zeta * omega / b


def evaluate(gains, params_path, start, seeds, duration=15.0):
    """Run one episode per seed, scored exactly like `pendulum-lab sim`."""
    from types import SimpleNamespace
    from pendulum_lab.cli import simulate
    from pendulum_lab.evaluation import summarize

    controller = Controller(params_path=params_path, config=dict(gains))
    reports = []
    for seed in seeds:
        args = SimpleNamespace(params=params_path, duration=duration, start=start,
                               render=False, gif=False, seed=seed, output=None)
        rows = []
        reason = simulate(args, controller, rows, episode=0)
        report = summarize(rows, reason, duration)
        # Balancing quality, measured over the last 10 s only, so a fall at the
        # start (caught by the swing-up, which has no PID gains) does not count.
        # Columns: time, arm, theta, arm_vel, pen_vel, action
        x = np.asarray(rows, dtype=float)[-10 * PROFILE.hz:]
        report["rms_arm_deg"] = float(np.degrees(np.sqrt(np.mean(x[:, 1] ** 2))))
        report["rms_theta_deg"] = float(np.degrees(np.sqrt(np.mean(x[:, 2] ** 2))))
        report["saturated"] = float(np.mean(np.abs(x[:, 5]) >= 0.999))  # share of ticks at full power
        # Command magnitude: how hard we push the motor (action is u / max_accel).
        u = x[:, 5] * PROFILE.max_accel
        report["rms_cmd"] = float(np.sqrt(np.mean(u**2)))                # rad/s^2
        report["max_cmd"] = float(np.max(np.abs(u)))                     # rad/s^2
        reports.append(report)
    return {
        "success_rate": float(np.mean([r["success"] for r in reports])),
        "rms_arm_deg": float(np.mean([r["rms_arm_deg"] for r in reports])),
        "rms_theta_deg": float(np.mean([r["rms_theta_deg"] for r in reports])),
        "saturated": float(np.mean([r["saturated"] for r in reports])),
        "rms_cmd": float(np.mean([r["rms_cmd"] for r in reports])),
        "max_cmd": float(max(r["max_cmd"] for r in reports)),
        "worst_arm_deg": float(max(r["max_arm_deg"] for r in reports)),   # kept for info only
    }


def rank(score):
    """Higher is better: first success, then a calm arm, then a still pendulum."""
    return (score["success_rate"], -score["rms_arm_deg"], -score["rms_theta_deg"])


GAIN_KEYS = ("kp", "kd", "ki", "ka", "kad")


def tune(params_path, integral=False, n_candidates=40, n_seeds=10, out_dir=None,
         best_path=None, rng_seed=0):
    """integral=False: ki stays 0 (PD + arm loop). integral=True: ki is searched too."""
    import csv
    import json
    from pathlib import Path

    tag = "pid_tuned_integral" if integral else "pid_tuned"
    out_dir = out_dir or f"runs/pid/{tag}"
    best_path = best_path or f"configs/{tag}.json"

    rng = np.random.default_rng(rng_seed)
    tune_seeds = range(n_seeds)                       # seeds used for tuning
    test_seeds = range(1000, 1000 + n_seeds)          # fresh seeds, only for the winner

    # Candidate 0 is the current hand-picked default, as a baseline.
    candidates = [{"kp": 373.0, "kd": 30.0, "ki": 0.0, "ka": 10.0, "kad": 10.0,
                   "omega": None, "zeta": None}]
    for _ in range(n_candidates):
        omega, zeta = rng.uniform(13.0, 20.0), rng.uniform(0.7, 1.2)
        kp, kd = gains_from_poles(omega, zeta, params_path)
        # With the integral, the pendulum loop is s^3 + b*kd*s^2 + (b*kp - a)*s + b*ki.
        # It stays stable while ki < kd*(b*kp - a) (Routh), ~6000 here; we stay far below.
        ki = rng.uniform(100.0, 2000.0) if integral else 0.0
        candidates.append({"kp": kp, "kd": kd, "ki": ki,
                           "ka": rng.uniform(3.0, 20.0), "kad": rng.uniform(3.0, 20.0),
                           "omega": omega, "zeta": zeta})

    results = []
    for i, cand in enumerate(candidates):
        gains = {k: cand[k] for k in GAIN_KEYS}
        score = evaluate(gains, params_path, "upright", tune_seeds)
        results.append({**cand, **score})
        print(f"[{i:2d}/{len(candidates) - 1}] kp={cand['kp']:6.1f} kd={cand['kd']:5.1f} "
              f"ki={cand['ki']:6.1f} ka={cand['ka']:5.1f} kad={cand['kad']:5.1f} "
              f"-> success={score['success_rate']:.2f} rms_arm={score['rms_arm_deg']:5.2f} deg "
              f"rms_theta={score['rms_theta_deg']:5.2f} deg saturated={score['saturated']:.2f}")

    results.sort(key=rank, reverse=True)
    best = {k: float(results[0][k]) for k in GAIN_KEYS}

    # Check the winner on seeds it never saw, plus the (deterministic) hanging start.
    test_upright = evaluate(best, params_path, "upright", test_seeds)
    test_hanging = evaluate(best, params_path, "hanging", [0])

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=False)
    with open(out / "candidates.csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(results[0].keys()))
        writer.writeheader()
        writer.writerows(results)
    (out / "best.json").write_text(json.dumps(
        {"gains": best, "integral": integral,
         "tune": {k: results[0][k] for k in
                  ("success_rate", "rms_arm_deg", "rms_theta_deg", "saturated", "worst_arm_deg")},
         "test_upright_fresh_seeds": test_upright, "test_hanging": test_hanging}, indent=2) + "\n")
    Path(best_path).write_text(json.dumps(best, indent=2) + "\n")

    print("\nbest gains:", best)
    print("fresh upright seeds:", test_upright)
    print("hanging start:", test_hanging)
    print(f"saved {out}/candidates.csv, {out}/best.json and {best_path}")


def plot_episode(npz_path, out_path=None):
    """Pendulum angle, arm angle and command over one logged episode, saved as a PNG."""
    from pathlib import Path

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from pendulum_lab.evaluation import COLUMNS

    x = np.load(npz_path)["samples"]
    col = {name: i for i, name in enumerate(COLUMNS)}
    t = x[:, col["time_s"]]
    theta = np.degrees(x[:, col["theta_rad"]])
    arm = np.degrees(x[:, col["arm_rad"]])
    u = x[:, col["action"]] * PROFILE.max_accel
    theta[1:][np.abs(np.diff(theta)) > 180] = np.nan     # no vertical line at the +-180 wrap

    # Balancing = the longest stretch inside the success band (|theta| <= 15 deg, |theta'| <= 4).
    ok = (np.abs(x[:, col["theta_rad"]]) <= math.radians(15)) & (np.abs(x[:, col["pen_vel_rad_s"]]) <= 4)
    start = best = run = 0
    for i, v in enumerate(ok):
        run = run + 1 if v else 0
        if run > best:
            best, start = run, i - run + 1
    t_up = t[start] if best else None

    blue, ink, muted, grid, shade = "#2a78d6", "#0b0b0b", "#52514e", "#e6e5e1", "#f1f0ec"
    plt.rcParams.update({"font.size": 10, "axes.edgecolor": muted, "axes.labelcolor": ink,
                         "xtick.color": muted, "ytick.color": muted})
    fig, axes = plt.subplots(3, 1, figsize=(8, 7), sharex=True, facecolor="#fcfcfb")
    panels = [
        (theta, "pendulum angle (deg)", [(15, "±15° success band")], (-190, 190)),
        (arm, "arm angle (deg)", [(100, "±100° arm limit")], (-110, 110)),
        (u, "command (rad/s²)", [(PROFILE.max_accel, "±50 rad/s² cap")], (-55, 55)),
    ]
    for ax, (y, label, lines, ylim) in zip(axes, panels):
        ax.set_facecolor("#fcfcfb")
        if t_up is not None:
            ax.axvspan(t[0], t_up, color=shade, lw=0)
        for level, text in lines:
            for sign in (1, -1):
                ax.axhline(sign * level, color=muted, lw=1, ls="--")
            ax.text(t[-1], level, text, ha="right", va="bottom", color=muted, fontsize=8)
        ax.plot(t, y, color=blue, lw=1.5)
        ax.set_ylabel(label)
        ax.set_ylim(*ylim)
        ax.grid(True, color=grid, lw=0.8)
        ax.spines[["top", "right"]].set_visible(False)
    if t_up is not None:
        above = axes[0].get_xaxis_transform()               # x in data, y in axes units
        axes[0].text(t_up / 2, 1.02, "swing-up", transform=above, ha="center", va="bottom",
                     color=muted, fontsize=9)
        axes[0].text((t_up + t[-1]) / 2, 1.02, f"balancing with PID (from {t_up:.1f} s)",
                     transform=above, ha="center", va="bottom", color=muted, fontsize=9)
    axes[-1].set_xlabel("time (s)")
    fig.suptitle("PID, hanging start (simulation)", color=ink, x=0.06, ha="left")
    fig.tight_layout()
    out_path = Path(out_path or Path(npz_path).with_name("trace.png"))
    fig.savefig(out_path, dpi=150, facecolor=fig.get_facecolor())
    print(f"saved {out_path}")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Random-search tuning of the PID gains in simulation")
    ap.add_argument("--params", default="configs/my_rig.json")
    ap.add_argument("--candidates", type=int, default=100)
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--integral", action="store_true",
                    help="also search ki (default: ki = 0)")
    ap.add_argument("--out-dir", help="default: runs/pid_tuned[_integral]")
    ap.add_argument("--best", help="default: configs/pid_tuned[_integral].json")
    ap.add_argument("--rng-seed", type=int, default=42)
    ap.add_argument("--plot", metavar="EPISODE_NPZ",
                    help="only plot one logged episode (e.g. runs/pid/pid_tuned_gif/episode_000.npz)")
    ap.add_argument("--score", action="store_true",
                    help="only re-score the starting values and the saved winner (no search)")
    a = ap.parse_args()
    if a.plot:
        plot_episode(a.plot)
    elif a.score:
        import json
        start = {"kp": 373.0, "kd": 30.0, "ki": 0.0, "ka": 10.0, "kad": 10.0}
        win = json.load(open(a.best or "configs/pid_tuned.json"))
        print("starting values, upright:", evaluate(start, a.params, "upright", range(a.seeds)))
        print("winner, upright:", evaluate(win, a.params, "upright", range(a.seeds)))
        print("winner, upright new starts:", evaluate(win, a.params, "upright", range(1000, 1000 + a.seeds)))
        print("winner, hanging:", evaluate(win, a.params, "hanging", [0]))
    else:
        tune(a.params, a.integral, a.candidates, a.seeds, a.out_dir, a.best, a.rng_seed)
