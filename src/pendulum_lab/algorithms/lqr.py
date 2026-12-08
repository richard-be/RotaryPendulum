"""Student implementation of LQR. See docs/assignment.md for the contract."""

import math

import numpy as np
from scipy.linalg import solve_continuous_are

from ..contracts import PROFILE, state_from_obs
from ..plant.pendulum_env import ARM_LENGTH_M, GRAVITY, PendulumParams



class Controller:
    def __init__(self, *, params_path, config, checkpoint=None):
        self.params_path = params_path
        self.config = config or {}
        # Rig physics come from params_path; config holds controller settings.
        self.params = PendulumParams.load(params_path)
        m = self.params.pendulum_mass_kg
        g = GRAVITY
        r = ARM_LENGTH_M
        J = self.params.pendulum_inertia_kg_m2
        ell = self.params.pendulum_com_m
        b_theta = self.params.pendulum_friction
        c = m * r * ell
        # D has no first-order contribution at stationary upright.
        self.dt = PROFILE.dt
        self.s = PROFILE.max_accel

        # Continuous-time model in simulator coordinates.
        # B maps physical acceleration u (rad/s²), not normalized action.
        # Positive arm acceleration produces positive pendulum acceleration at upright.
        self.A = np.array([
            [0, 0, 1, 0],
            [0, 0, 0, 1],
            [0, 0, 0, 0],
            [0, m * g * ell / J, 0, -b_theta / J],
        ], dtype=float)
        self.B = np.array([[0], [0], [1], [c / J]], dtype=float)

        # Diagonal weights follow [arm, theta, arm_velocity, pendulum_velocity].
        # R penalizes physical acceleration squared with this choice of B.
        weights = np.asarray(self.config.get("lqr_Q", [20.0, 60.0, 1.0, 2.0]), dtype=float)
        penalty = float(self.config.get("lqr_R", 0.05))
        if weights.shape != (4,) or not np.isfinite(weights).all() or np.any(weights < 0):
            raise ValueError("lqr_Q must contain four finite nonnegative diagonal weights")
        if not np.isfinite(penalty) or penalty <= 0:
            raise ValueError("lqr_R must be finite and positive")
        self.Q = np.diag(weights)
        self.R = np.array([[penalty]], dtype=float)

        # Expected shapes: P (4, 4), K (1, 4). Use @ for matrix products.
        self.P = solve_continuous_are(self.A, self.B, self.Q, self.R)
        self.K = np.linalg.solve(self.R, self.B.T @ self.P)

        # Complete swing-up and handover implementation copied from alg/pid.
        self.swing_up = SwingUp(params_path, self.config)
        self.reset()

    def reset(self):
        self.up = False

    def act(self, observation):
        """Return one normalized acceleration in [-1, 1] from a (24,) observation."""
        state = state_from_obs(observation)
        # state = [arm, theta, arm_velocity, pendulum_velocity].
        self.up = self.swing_up.should_balance(state[1], state[3], self.up)
        if self.up:
            u = -(self.K @ state).item()
        else:
            u = self.swing_up.command(*state)
        return float(np.clip(u / self.s, -1.0, 1.0))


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
