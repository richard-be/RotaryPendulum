"""Student implementation of ILQR. See docs/assignment.md for the contract."""
import math
from time import perf_counter

import numpy as np

from ..contracts import PROFILE, state_from_obs, wrap
from ..plant.pendulum_env import ARM_LENGTH_M, GRAVITY, PendulumParams


class Controller:
    def __init__(self, *, params_path, config, checkpoint=None):
        self.params_path = params_path
        self.config = config or {}

        self.T = 15  # Horizon in control steps, not seconds.
        # Assignment order for x: [arm, theta, arm_velocity, pendulum_velocity].
        # arm = 0 is centered; theta = 0 is upright. No reordering or sign flips.
        self.x_initial = np.zeros(4, dtype=float)

        self.cost_eps = 0.01  # Convergence criterion.
        self.total_cost = 0.0  # Keep separate from the cost() method.
        self.time_budget_ms = float(self.config.get("time_budget_ms", 10.0))
        self.regularization = float(self.config.get("regularization", 1e-6))
        if not np.isfinite(self.time_budget_ms) or not 0 < self.time_budget_ms < PROFILE.dt * 1000:
            raise ValueError("time_budget_ms must be positive and below the 20 ms control period")
        if not np.isfinite(self.regularization) or self.regularization < 0:
            raise ValueError("regularization must be finite and nonnegative")

        # MuJoCo-tuned from the LQR weights, with a larger input penalty.
        self.q_arm = 20.0
        self.q_pend = 60.0
        self.q_v_arm = 1.0
        self.q_v_pend = 2.0
        self.r_u = 0.1  # Physical acceleration penalty; self.r below is arm length.
        # Terminal diagonal: [arm, pendulum angle, arm speed, pendulum speed].
        self.q_final = np.array([20.0, 60.0, 1.0, 2.0])

        # T inputs produce T+1 states, including the initial state.
        # x_seq[t] uses the same assignment state order as x_initial.
        self.x_seq = np.zeros((self.T + 1, 4), dtype=float)
        self.u_seq = np.zeros(self.T, dtype=float)  # Physical acceleration, rad/s².
        self.dt = PROFILE.dt

        self.params = PendulumParams.load(params_path)
        self.m = self.params.pendulum_mass_kg
        self.g = GRAVITY
        self.r = ARM_LENGTH_M

        self.J = self.params.pendulum_inertia_kg_m2
        self.l = self.params.pendulum_com_m
        self.b_t = self.params.pendulum_friction
        self.c = self.m * self.r * self.l

        # Match the transverse/longitudinal COM inertias in build_mjcf().
        I_com_transverse = max(1e-7, self.J - self.m * self.l**2)
        I_com_longitudinal = 1e-7
        self.D = self.m * self.l**2 + I_com_transverse - I_com_longitudinal

        self.swing = SwingUp(params_path, self.config)
        self.reset()

    def reset(self):
        self.balancing = False
        self._first_action = True
        self.x_seq.fill(0.0)
        self.u_seq.fill(0.0)
        self.total_cost = 0.0
        self.cost_history = []

    def act(self, observation):
        """Return one normalized acceleration in [-1, 1] from a (24,) observation."""
        self.x_initial = state_from_obs(observation)
        arm, theta, arm_vel, pen_vel = self.x_initial
        was_balancing = self.balancing
        # Near-upright starts can balance immediately, even when moving away
        # from upright. Later swing-up handovers keep the PID approach rule.
        if self._first_action and abs(theta) < self.swing.catch and abs(pen_vel) < 1.0:
            self.balancing = True
        else:
            self.balancing = self.swing.should_balance(theta, pen_vel, self.balancing)
        self._first_action = False

        if self.balancing:
            if was_balancing:
                # The first input was applied last tick. Shift the remaining plan,
                # repeating its final input to fill the end of the horizon.
                self.u_seq[:-1] = self.u_seq[1:].copy()
            else:
                # A plan from before swing-up is no longer a useful warm start.
                self.u_seq.fill(0.0)
            # The iLQR optimizer must supply physical acceleration in rad/s².
            u = self.LQR()
        else:
            u = self.swing.command(*self.x_initial)
        return float(np.clip(u / PROFILE.max_accel, -1.0, 1.0))

    def forward(self):
        """Roll out physical accelerations using explicit Euler integration.

        State order: [arm, theta, arm_velocity, pendulum_velocity].
        This ideal model omits dry friction, actuator delay, and speed limits.
        """
        trajectory = np.empty_like(self.x_seq)
        trajectory[0] = self.x_initial
        for t in range(self.T):
            trajectory[t + 1] = self._step(trajectory[t], self.u_seq[t])
        self.x_seq[:] = trajectory
        return self.x_seq

    def _step(self, state, u):
        """One nonlinear Euler step, shared by nominal and candidate rollouts."""
        arm, theta, arm_vel, pen_vel = state
        cos_t = math.cos(theta)
        sin_t = math.sin(theta)
        pen_accel = (
            self.c * cos_t * u
            + self.D * sin_t * cos_t * arm_vel**2
            + self.m * self.g * self.l * sin_t
            - self.b_t * pen_vel
        ) / self.J
        return state + self.dt * np.array([arm_vel, pen_vel, u, pen_accel])

    def cost(self, x_seq=None, u_seq=None):
        """Return a trajectory's cost without modifying controller state."""
        x_seq = self.x_seq if x_seq is None else x_seq
        u_seq = self.u_seq if u_seq is None else u_seq
        # Only x_0,...,x_{T-1} have matching inputs u_0,...,u_{T-1}.
        # The desired state is zero: arm centered, pendulum upright, at rest.
        states = x_seq[:-1]
        # Shortest pendulum-angle error in [-pi, pi); arm travel is not periodic.
        # The squared cost is continuous, but its derivative jumps at +/-pi.
        theta_error = wrap(states[:, 1])
        stage_cost_vec = (
            self.q_arm * states[:, 0]**2
            + self.q_pend * theta_error**2
            + self.q_v_arm * states[:, 2]**2
            + self.q_v_pend * states[:, 3]**2
            + self.r_u * u_seq**2
        )
        stage_cost = self.dt * np.sum(stage_cost_vec)

        # The terminal cost applies only to x_T: no input penalty or dt factor.
        arm, theta, arm_vel, pen_vel = x_seq[-1]
        theta_error_final = wrap(theta)
        final_cost = (
            self.q_final[0] * arm**2
            + self.q_final[1] * theta_error_final**2
            + self.q_final[2] * arm_vel**2
            + self.q_final[3] * pen_vel**2
        )
        return float(stage_cost + final_cost)

    def _linearize(self):
        """Discrete Euler Jacobians at every nominal state/input pair."""
        theta = self.x_seq[:-1, 1]
        v = self.x_seq[:-1, 2]
        sin_t = np.sin(theta)
        cos_t = np.cos(theta)
        a_theta = (
            -self.c * self.u_seq * sin_t
            + self.D * v**2 * np.cos(2 * theta)
            + self.m * self.g * self.l * cos_t
        ) / self.J
        a_v = 2 * self.D * v * sin_t * cos_t / self.J

        A = np.broadcast_to(np.eye(4), (self.T, 4, 4)).copy()
        A[:, 0, 2] = self.dt
        A[:, 1, 3] = self.dt
        A[:, 3, 1] = self.dt * a_theta
        A[:, 3, 2] = self.dt * a_v
        A[:, 3, 3] = 1 - self.dt * self.b_t / self.J
        B = np.zeros((self.T, 4, 1))
        B[:, 2, 0] = self.dt
        B[:, 3, 0] = self.dt * self.c * cos_t / self.J
        return A, B

    def _backward_pass(self, A, B, regularization):
        """Return feedforward k (T,) and feedback K (T, 4) corrections."""
        weights = np.array([self.q_arm, self.q_pend, self.q_v_arm, self.q_v_pend])
        state_errors = self.x_seq.copy()
        state_errors[:, 1] = wrap(state_errors[:, 1])

        # V(x_T) = Phi(x_T); these derivatives have no dt multiplier.
        V_x = 2.0 * self.q_final * state_errors[-1]
        V_xx = 2.0 * np.diag(self.q_final)
        c_xx = 2.0 * self.dt * np.diag(weights)
        c_uu = 2.0 * self.dt * self.r_u
        k = np.zeros(self.T)
        K = np.zeros((self.T, 4))

        for t in range(self.T - 1, -1, -1):
            a = A[t]
            b = B[t, :, 0]  # A single physical acceleration input.
            c_x = 2.0 * self.dt * weights * state_errors[t]
            c_u = 2.0 * self.dt * self.r_u * self.u_seq[t]

            Q_x = c_x + a.T @ V_x
            Q_u = c_u + b @ V_x
            Q_xx = c_xx + a.T @ V_xx @ a
            Q_uu = c_uu + b @ V_xx @ b
            Q_ux = b @ V_xx @ a  # c_ux = 0 for our separable stage cost.

            curvature = Q_uu + regularization
            if not np.isfinite(curvature) or curvature <= 0:
                raise np.linalg.LinAlgError("Input Hessian must be positive")
            # Scalar equivalents of solving Q_uu*k = -Q_u and Q_uu*K = -Q_ux.
            k[t] = -Q_u / curvature
            K[t] = -Q_ux / curvature

            # Full substitution formulas remain valid with regularized gains.
            V_x = Q_x + K[t] * Q_u + Q_ux * k[t] + K[t] * Q_uu * k[t]
            V_xx = (
                Q_xx + np.outer(K[t], Q_ux) + np.outer(Q_ux, K[t])
                + Q_uu * np.outer(K[t], K[t])
            )
            V_xx = 0.5 * (V_xx + V_xx.T)
            if not np.isfinite(V_x).all() or not np.isfinite(V_xx).all():
                raise np.linalg.LinAlgError("Non-finite value derivatives")
        return k, K

    def LQR(self):
        """Optimize until convergence or the timer expires between iterations.

        An iteration already in progress finishes before the next timer check.
        """
        deadline = perf_counter() + self.time_budget_ms / 1000.0
        np.clip(self.u_seq, -PROFILE.max_accel, PROFILE.max_accel, out=self.u_seq)
        self.forward()
        self.total_cost = self.cost()
        self.cost_history = [self.total_cost]
        regularization = self.regularization

        while perf_counter() < deadline:
            A, B = self._linearize()
            try:
                k, K = self._backward_pass(A, B, regularization)
            except np.linalg.LinAlgError:
                regularization = max(1e-6, regularization * 10.0)
                if regularization > 1e8:
                    break
                continue

            previous_cost = self.total_cost
            accepted = False
            # Use the full feedforward correction for now.
            # Optional later: line search over alpha*k[t] if the full update fails.
            candidate_x = np.empty_like(self.x_seq)
            candidate_u = np.empty_like(self.u_seq)
            candidate_x[0] = self.x_initial
            for t in range(self.T):
                delta_x = candidate_x[t] - self.x_seq[t]
                delta_x[1] = wrap(delta_x[1])
                candidate_u[t] = np.clip(
                    self.u_seq[t] + k[t] + K[t] @ delta_x,
                    -PROFILE.max_accel, PROFILE.max_accel,
                )
                candidate_x[t + 1] = self._step(candidate_x[t], candidate_u[t])
            candidate_cost = self.cost(candidate_x, candidate_u)
            if np.isfinite(candidate_cost) and candidate_cost < previous_cost:
                self.x_seq[:] = candidate_x
                self.u_seq[:] = candidate_u
                self.total_cost = candidate_cost
                self.cost_history.append(candidate_cost)
                regularization *= 0.1
                accepted = True

            if accepted:
                if previous_cost - self.total_cost <= self.cost_eps:
                    break
            elif np.max(np.abs(k)) <= 1e-8:
                break
            else:
                regularization = max(1e-6, regularization * 10.0)
                if regularization > 1e8:
                    break
        # Apply the first input of the latest accepted trajectory.
        return float(self.u_seq[0])

# ---------------------------------------------------------------------------
# Swing-up (extra logic, ). Self-contained so the same block can be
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
