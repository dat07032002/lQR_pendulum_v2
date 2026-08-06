"""Box- and slew-constrained linear MPC derived from the MuJoCo plant."""

from __future__ import annotations

from dataclasses import dataclass
from time import perf_counter

import numpy as np
import scipy.linalg
import scipy.optimize

from .model import DiscreteModel


@dataclass(frozen=True)
class MPCConfig:
    horizon: int = 30
    q_arm: float = 5.0
    q_pole: float = 250.0
    q_arm_rate: float = 0.20
    q_pole_rate: float = 4.0
    r_voltage: float = 0.20
    r_delta_voltage: float = 0.35
    voltage_limit: float = 8.5
    delta_voltage_limit: float = 2.0
    max_iterations: int = 60


@dataclass(frozen=True)
class MPCResult:
    voltage: float
    success: bool
    solve_time_s: float
    iterations: int
    predicted_terminal_state: np.ndarray


class LinearMPC:
    """Condensed finite-horizon QP with voltage and voltage-slew constraints."""

    def __init__(self, model: DiscreteModel, config: MPCConfig | None = None) -> None:
        self.model = model
        self.config = config or MPCConfig()
        self.n = model.A.shape[0]
        self.N = self.config.horizon
        self._build_problem()
        self.last_voltage = 0.0
        self.warm_start = np.zeros(self.N, dtype=float)

    def _build_problem(self) -> None:
        A, B, n, N = self.model.A, self.model.B, self.n, self.N
        sx = np.zeros((N * n, n), dtype=float)
        su = np.zeros((N * n, N), dtype=float)
        for i in range(N):
            sx[i*n:(i+1)*n] = np.linalg.matrix_power(A, i + 1)
            for j in range(i + 1):
                su[i*n:(i+1)*n, j:j+1] = np.linalg.matrix_power(A, i - j) @ B

        c = self.config
        Q = np.diag([c.q_arm, c.q_pole, c.q_arm_rate, c.q_pole_rate])
        R = np.array([[c.r_voltage]])
        terminal = scipy.linalg.solve_discrete_are(A, B, Q, R)
        q_blocks = [Q] * (N - 1) + [terminal]
        qbar = scipy.linalg.block_diag(*q_blocks)

        difference = np.eye(N)
        difference[1:, :-1] -= np.eye(N - 1)
        self.difference = difference
        self.sx = sx
        self.su = su
        self.hessian = 2.0 * (
            su.T @ qbar @ su
            + c.r_voltage * np.eye(N)
            + c.r_delta_voltage * difference.T @ difference
        )
        self.hessian = 0.5 * (self.hessian + self.hessian.T)
        self.state_gradient = 2.0 * su.T @ qbar @ sx

    def reset(self, voltage: float = 0.0) -> None:
        self.last_voltage = float(voltage)
        self.warm_start.fill(self.last_voltage)

    def command(self, state: np.ndarray) -> MPCResult:
        c = self.config
        x = np.asarray(state, dtype=float).reshape(self.n)
        offset = np.zeros(self.N, dtype=float)
        offset[0] = -self.last_voltage
        gradient = self.state_gradient @ x + 2.0 * c.r_delta_voltage * (
            self.difference.T @ offset
        )

        def objective(u: np.ndarray) -> float:
            return float(0.5 * u @ self.hessian @ u + gradient @ u)

        def jacobian(u: np.ndarray) -> np.ndarray:
            return self.hessian @ u + gradient

        lower = np.full(self.N, -c.delta_voltage_limit)
        upper = np.full(self.N, c.delta_voltage_limit)
        lower[0] += self.last_voltage
        upper[0] += self.last_voltage
        slew = scipy.optimize.LinearConstraint(self.difference, lower, upper)
        bounds = scipy.optimize.Bounds(
            np.full(self.N, -c.voltage_limit),
            np.full(self.N, c.voltage_limit),
        )

        initial = np.r_[self.warm_start[1:], self.warm_start[-1]]
        initial = np.clip(initial, -c.voltage_limit, c.voltage_limit)
        initial[0] = np.clip(
            initial[0],
            self.last_voltage - c.delta_voltage_limit,
            self.last_voltage + c.delta_voltage_limit,
        )
        started = perf_counter()
        solution = scipy.optimize.minimize(
            objective,
            initial,
            jac=jacobian,
            method="SLSQP",
            bounds=bounds,
            constraints=(slew,),
            options={"maxiter": c.max_iterations, "ftol": 1e-7, "disp": False},
        )
        elapsed = perf_counter() - started
        if solution.success and np.all(np.isfinite(solution.x)):
            sequence = np.asarray(solution.x, dtype=float)
            voltage = float(sequence[0])
            self.warm_start = sequence
        else:
            voltage = 0.0
            sequence = np.zeros(self.N, dtype=float)

        self.last_voltage = voltage
        prediction = self.sx @ x + self.su @ sequence
        return MPCResult(
            voltage=voltage,
            success=bool(solution.success),
            solve_time_s=elapsed,
            iterations=int(getattr(solution, "nit", 0)),
            predicted_terminal_state=prediction[-self.n:].copy(),
        )

