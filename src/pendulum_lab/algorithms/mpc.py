import math
from time import perf_counter

import numpy as np

from ..contracts import PROFILE, state_from_obs, wrap
from ..plant.pendulum_env import ARM_LENGTH_M, GRAVITY, PendulumParams
from .lqr import SwingUp


class Controller:
    def __init__(self, *, params_path, config, checkpoint=None):
        # The assignment allows a checkpoint argument for all algorithms. MPC
        # has no learned parameters, so there is nothing to load from it.
        del checkpoint
        self.params_path = params_path
        self.config = config or {}
        c = self.config

        # These are the simulator-wide timing and safety limits.  The MPC
        # acceleration limit is intentionally lower than the interface limit:
        # using the whole +/-50 rad/s^2 range makes the local optimizer too
        # aggressive in the presence of the simulator's transport delay.
        self.dt = PROFILE.dt
        self.max_accel = PROFILE.max_accel
        self.control_limit = float(c.get("mpc_accel_limit", 25.0))
        self.arm_limit = math.radians(PROFILE.arm_limit_deg)
        self.speed_limit = float(c.get("speed_limit", 5.0))

        # A horizon of 12 means that each optimization sees 12 * 0.02 = 0.24
        # seconds of future behavior.  This is short enough for a predictable
        # control-loop runtime and long enough to see the pendulum response.
        self.horizon = int(c.get("horizon", 12))
        self.iterations = int(c.get("iterations", 2))
        self.time_budget_ms = float(c.get("time_budget_ms", 5.0))
        if not 1 <= self.horizon <= 40:
            raise ValueError("horizon must be between 1 and 40")
        if not 1 <= self.iterations <= 10:
            raise ValueError("iterations must be between 1 and 10")
        if not np.isfinite(self.time_budget_ms) or not 0 < self.time_budget_ms < 20:
            raise ValueError("time_budget_ms must be finite and below 20 ms")
        if not np.isfinite(self.speed_limit) or self.speed_limit <= 0:
            raise ValueError("speed_limit must be finite and positive")
        if not np.isfinite(self.control_limit) or not 0 < self.control_limit <= self.max_accel:
            raise ValueError("mpc_accel_limit must be finite and in (0, max_accel]")

        # Load the identified rig parameters rather than hard-coding mass,
        # center-of-mass distance, inertia, or friction.  This lets the same
        # controller be retuned for a different physical pendulum.
        p = PendulumParams.load(params_path)
        self.m = p.pendulum_mass_kg
        self.l = p.pendulum_com_m
        self.J = p.pendulum_inertia_kg_m2
        self.b = p.pendulum_friction

        # In the acceleration-input model, the arm acceleration directly
        # drives the pendulum through m * r * l.  The pendulum equation used
        # below is:
        #
        #   theta_ddot = (
        #       m*r*l*cos(theta)*u
        #       + D*sin(theta)*cos(theta)*arm_vel^2
        #       + m*g*l*sin(theta)
        #       - b*theta_dot
        #   ) / J
        #
        # D is the inertia term associated with the arm-speed nonlinear
        # coupling.  ``inertia_correction`` is the portion of the measured
        # pivot inertia not explained by m*l^2.
        self.coupling = self.m * ARM_LENGTH_M * self.l
        self.inertia_correction = max(1e-7, self.J - self.m * self.l**2)
        self.gravity = GRAVITY

        # Stage and terminal cost weights.  MPC tries to keep the arm centered,
        # the pendulum upright, and both velocities small while using little
        # acceleration.  The terminal weights make the end of the short
        # horizon behave like the beginning of a longer horizon.
        self.q = np.asarray(c.get("mpc_Q", [20.0, 75.0, 1.0, 2.0]), dtype=float)
        self.q_terminal = np.asarray(
            c.get("mpc_Q_terminal", [30.0, 110.0, 2.0, 4.0]), dtype=float
        )
        self.r = float(c.get("mpc_R", 0.08))
        if (self.q.shape != (4,) or self.q_terminal.shape != (4,)
                or not np.isfinite(self.q).all()
                or not np.isfinite(self.q_terminal).all()
                or np.any(self.q < 0) or np.any(self.q_terminal < 0)
                or not np.isfinite(self.r) or self.r <= 0):
            raise ValueError("MPC weights must be finite, nonnegative, and correctly shaped")

        # ``x_seq`` and ``u_seq`` hold the current predicted trajectory and
        # control plan.  They are also the warm start for the next MPC tick.
        self.swing_up = SwingUp(params_path, self.config)
        self.x_seq = np.zeros((self.horizon + 1, 4), dtype=float)
        self.u_seq = np.zeros(self.horizon, dtype=float)
        self.balancing = False
        self.previous_u = 0.0
        self.reset()

    def reset(self):
        """Clear all episode-local mode and warm-start state."""
        self.balancing = False
        self.previous_u = 0.0
        self.x_seq.fill(0.0)
        self.u_seq.fill(0.0)

    def act(self, observation):
        """Return one normalized acceleration for the newest observation."""
        # ``state_from_obs`` selects the newest of the four observation
        # frames and converts sin(theta), cos(theta) back to a wrapped angle.
        state = state_from_obs(observation)
        was_balancing = self.balancing

        # Handover is deliberately hysteretic.  The catch condition prevents
        # switching into MPC during a fast pass through upright; the larger
        # release angle keeps MPC active until the pendulum has genuinely
        # fallen away from the equilibrium.
        if not self.balancing:
            self.balancing = (
                abs(state[1]) < self.swing_up.catch and abs(state[3]) < 1.0
            ) or self.swing_up.should_balance(state[1], state[3], False)
        else:
            self.balancing = abs(state[1]) < self.swing_up.release

        if not self.balancing:
            # Swing-up is stateless: it chooses the sign of acceleration from
            # the pendulum's energy and adds arm-centering feedback.
            u = self.swing_up.command(*state)
            self.previous_u = float(np.clip(u, -self.max_accel, self.max_accel))
            return float(np.clip(self.previous_u / self.max_accel, -1.0, 1.0))

        if not was_balancing:
            # A plan generated before handover describes the wrong operating
            # region, so start the first balancing optimization from zero.
            self.u_seq.fill(0.0)
        else:
            # Receding-horizon operation: discard the acceleration just
            # applied, move the remaining plan one step earlier, and repeat
            # its last value to keep the warm start the correct length.
            self.u_seq[:-1] = self.u_seq[1:]
            self.u_seq[-1] = self.u_seq[-2] if self.horizon > 1 else self.u_seq[-1]

        # Only the first optimized acceleration is applied.  The rest is
        # retained as a prediction and will be reconsidered next tick.
        u = self._optimize(state)
        u = self._safe_acceleration(state, u)
        self.previous_u = u
        return float(np.clip(u / self.max_accel, -1.0, 1.0))

    def _step(self, x, u):
        """Advance the nominal four-state model by one Euler control tick.

        This is an intentionally lightweight prediction model.  It captures
        gravity, viscous friction, acceleration-to-pendulum coupling, and the
        arm-speed nonlinear term.  The real simulator also has a delayed
        actuator planner and observation staleness; the controller compensates
        for that mismatch mainly through its conservative acceleration limit,
        short horizon, and feedback replanning every 20 ms.
        """
        arm, theta, arm_vel, pen_vel = x
        sin_t, cos_t = math.sin(theta), math.cos(theta)
        pen_accel = (
            self.coupling * cos_t * u
            + self.inertia_correction * sin_t * cos_t * arm_vel**2
            + self.m * self.gravity * self.l * sin_t
            - self.b * pen_vel
        ) / self.J
        return x + self.dt * np.array([arm_vel, pen_vel, u, pen_accel])

    def _rollout(self, x0, controls):
        """Predict all horizon states for a candidate physical input sequence."""
        trajectory = np.empty((self.horizon + 1, 4), dtype=float)
        trajectory[0] = x0
        for i, u in enumerate(controls):
            trajectory[i + 1] = self._step(trajectory[i], u)
        return trajectory

    def _cost(self, trajectory, controls):
        """Evaluate a candidate trajectory, including soft safety penalties.

        The angle is wrapped before squaring so equivalent representations of
        the same physical pendulum orientation have the same cost.  Arm
        position and speed limits are soft penalties during optimization; the
        hard final-step protection is implemented in ``_safe_acceleration``.
        """
        states = trajectory[:-1]
        theta = np.array([wrap(v) for v in states[:, 1]])
        cost = self.dt * float(np.sum(
            self.q[0] * states[:, 0] ** 2
            + self.q[1] * theta ** 2
            + self.q[2] * states[:, 2] ** 2
            + self.q[3] * states[:, 3] ** 2
            + self.r * controls ** 2
        ))
        terminal = trajectory[-1].copy()
        terminal[1] = wrap(terminal[1])
        cost += float(np.sum(self.q_terminal * terminal ** 2))
        # Penalize predicted violations strongly enough that the optimizer
        # prefers to slow down before reaching the simulator's arm envelope.
        arm_excess = np.maximum(np.abs(trajectory[:, 0]) - self.arm_limit, 0.0)
        speed_excess = np.maximum(np.abs(trajectory[:, 2]) - self.speed_limit, 0.0)
        return cost + 2_000.0 * float(np.sum(arm_excess**2 + speed_excess**2))

    def _linearize(self, trajectory, controls):
        """Compute discrete Jacobians along the current nominal trajectory.

        For each prediction step, construct matrices A and B such that:

            delta_x_next ~= A * delta_x + B * delta_u

        The backward pass uses these local linear models to cheaply estimate
        how changing a future acceleration changes the total cost.
        """
        a = np.zeros((self.horizon, 4, 4), dtype=float)
        b = np.zeros((self.horizon, 4), dtype=float)
        for i in range(self.horizon):
            theta = trajectory[i, 1]
            arm_vel = trajectory[i, 2]
            sin_t, cos_t = math.sin(theta), math.cos(theta)
            d_theta = (
                -self.coupling * controls[i] * sin_t
                + self.inertia_correction * arm_vel**2 * math.cos(2 * theta)
                + self.m * self.gravity * self.l * cos_t
            ) / self.J
            d_arm_vel = 2 * self.inertia_correction * arm_vel * sin_t * cos_t / self.J
            a[i] = np.eye(4)
            a[i, 0, 2] = self.dt
            a[i, 1, 3] = self.dt
            a[i, 3, 1] = self.dt * d_theta
            a[i, 3, 2] = self.dt * d_arm_vel
            a[i, 3, 3] = 1.0 - self.dt * self.b / self.J
            b[i, 2] = self.dt
            b[i, 3] = self.dt * self.coupling * cos_t / self.J
        return a, b

    def _optimize(self, state):
        """Improve the warm-started plan using a bounded iLQR iteration.

        The method is a small sequential-quadratic MPC solver:

        1. Roll out the current plan.
        2. Linearize the dynamics along that rollout.
        3. Run a backward dynamic-programming pass to obtain feedforward
           corrections ``k`` and feedback gains ``gain``.
        4. Try line-search step sizes and keep only a lower-cost rollout.

        The wall-clock deadline is checked between iterations so the policy
        cannot spend an unbounded amount of time inside one control tick.
        """
        deadline = perf_counter() + self.time_budget_ms / 1000.0
        # Keep every predicted acceleration inside the controller's chosen
        # physical limit before optimization begins.
        controls = np.clip(self.u_seq, -self.control_limit, self.control_limit)
        trajectory = self._rollout(state, controls)
        current_cost = self._cost(trajectory, controls)
        for _ in range(self.iterations):
            if perf_counter() >= deadline:
                break
            A, B = self._linearize(trajectory, controls)

            # Terminal value derivatives seed the backward pass.  The angle
            # component must use the wrapped angle because theta and
            # theta +/- 2*pi are the same physical state.
            v_x = 2.0 * self.q_terminal * trajectory[-1]
            v_x[1] = 2.0 * self.q_terminal[1] * wrap(trajectory[-1, 1])
            v_xx = 2.0 * np.diag(self.q_terminal)
            k = np.zeros(self.horizon)
            gain = np.zeros((self.horizon, 4))
            for i in range(self.horizon - 1, -1, -1):
                # Quadratic approximation of the local action-value function:
                # Q(delta_x, delta_u) ~= ...
                # ``q_u`` is the cost gradient for changing this input;
                # ``q_uu`` is its scalar curvature because the input is 1-D.
                x = trajectory[i].copy()
                x[1] = wrap(x[1])
                q_x = 2 * self.dt * self.q * x + A[i].T @ v_x
                q_u = 2 * self.dt * self.r * controls[i] + B[i] @ v_x
                q_xx = 2 * self.dt * np.diag(self.q) + A[i].T @ v_xx @ A[i]
                q_uu = 2 * self.dt * self.r + B[i] @ v_xx @ B[i]
                q_ux = B[i] @ v_xx @ A[i]
                # Regularize degenerate/negative curvature rather than
                # dividing by zero.  This is a defensive numerical guard for
                # unusual states, not a change to the physical model.
                denominator = max(float(q_uu), 1e-6)
                k[i] = -float(q_u) / denominator
                gain[i] = -q_ux / denominator

                # Bellman-style value-function recursion.  Symmetrizing the
                # Hessian limits floating-point asymmetry over many steps.
                v_x = q_x + gain[i] * q_u + q_ux * k[i] + denominator * gain[i] * k[i]
                v_xx = q_xx + np.outer(gain[i], q_ux) + np.outer(q_ux, gain[i])
                v_xx += denominator * np.outer(gain[i], gain[i])
                v_xx = (v_xx + v_xx.T) * 0.5

            accepted = False
            # Full Newton steps can overshoot because the dynamics are
            # nonlinear.  Backtracking preserves only strictly improving
            # candidate plans.
            for alpha in (1.0, 0.5, 0.25):
                candidate_u = np.empty_like(controls)
                candidate_x = np.empty_like(trajectory)
                candidate_x[0] = state
                for i in range(self.horizon):
                    # Feedback correction makes the planned sequence useful
                    # even when the newly rolled-out state differs from the
                    # nominal trajectory.
                    error = candidate_x[i] - trajectory[i]
                    error[1] = wrap(error[1])
                    candidate_u[i] = np.clip(
                        controls[i] + alpha * k[i] + gain[i] @ error,
                        -self.control_limit, self.control_limit,
                    )
                    candidate_x[i + 1] = self._step(candidate_x[i], candidate_u[i])
                candidate_cost = self._cost(candidate_x, candidate_u)
                if np.isfinite(candidate_cost) and candidate_cost < current_cost:
                    controls, trajectory, current_cost = candidate_u, candidate_x, candidate_cost
                    accepted = True
                    break
            if not accepted:
                break
        self.u_seq[:] = controls
        self.x_seq[:] = trajectory
        return float(controls[0])

    def _safe_acceleration(self, state, command):
        """Apply hard one-step safety rules to the optimizer's first command.

        The optimizer sees soft constraints over its prediction horizon.  This
        final guard is independent of optimizer quality: if the arm is already
        close to its travel limit or speed rail and still moving outward, it
        commands braking acceleration immediately.
        """
        arm, _, arm_vel, _ = state
        command = float(np.clip(command, -self.control_limit, self.control_limit))
        if abs(arm) >= self.arm_limit - math.radians(5) and arm * arm_vel > 0:
            command = -math.copysign(self.control_limit, arm)
        if abs(arm_vel) >= self.speed_limit and arm_vel * command > 0:
            command = -math.copysign(self.control_limit, arm_vel)
        return command
