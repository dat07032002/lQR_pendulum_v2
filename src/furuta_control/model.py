"""Fresh local model identification from the independent MuJoCo plant."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .sim import FurutaSim, FurutaState


def balance_state(state: FurutaState) -> np.ndarray:
    """Return [arm, pole-from-upright, arm-rate, pole-rate]."""
    return np.array(
        [state.phi, state.theta, state.phi_dot, state.theta_dot], dtype=float
    )


@dataclass(frozen=True)
class DiscreteModel:
    A: np.ndarray
    B: np.ndarray
    dt: float


def identify_upright_model(
    *, control_dt: float = 0.005, voltage_limit: float = 8.5
) -> DiscreteModel:
    """Finite-difference the MuJoCo transition about level-board upright.

    Coulomb friction is removed only while differentiating because its derivative
    is undefined at zero velocity. The validation plant retains measured friction,
    making controller tests deliberately harder than the internal MPC model.
    """
    sim = FurutaSim(control_dt=control_dt, voltage_limit=voltage_limit)
    sim.model.dof_frictionloss[:] = 0.0
    keys = ("phi", "theta", "phi_dot", "theta_dot")
    eps = (1e-5, 1e-5, 1e-4, 1e-4)
    A = np.zeros((4, 4), dtype=float)

    def transition(**kwargs: float) -> np.ndarray:
        sim.reset(**kwargs)
        return balance_state(sim.step(0.0))

    for column, (key, delta) in enumerate(zip(keys, eps)):
        positive = {name: 0.0 for name in keys}
        negative = positive.copy()
        positive[key] = delta
        negative[key] = -delta
        A[:, column] = (transition(**positive) - transition(**negative)) / (2.0 * delta)

    du = 1e-3
    sim.reset(theta=0.0)
    plus = balance_state(sim.step(du))
    sim.reset(theta=0.0)
    minus = balance_state(sim.step(-du))
    B = ((plus - minus) / (2.0 * du)).reshape(4, 1)
    return DiscreteModel(A=A, B=B, dt=control_dt)

