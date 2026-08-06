"""Energy swing-up and IMU-aware moving-equilibrium LQR supervisor."""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum

import numpy as np

from .energy_shaping import EnergyShapingConfig, EnergyShapingController
from .lqr import EquilibriumReference, GravityEquilibriumPlanner, LQROutput, MovingBoardLQR
from .model import DiscreteModel, identify_upright_model
from .sim import FurutaState


class LQRMode(str, Enum):
    SWING_UP = "swing_up"
    LQR_BALANCE = "lqr_balance"
    SAFE = "safe"


@dataclass(frozen=True)
class HybridLQRConfig:
    capture_angle_deg: float = 20.0
    capture_pole_rate: float = 8.0
    capture_arm_rate: float = 20.0
    capture_confirm_steps: int = 2
    exit_angle_deg: float = 45.0
    hard_arm_limit_deg: float = 300.0


@dataclass(frozen=True)
class HybridLQROutput:
    voltage: float
    mode: LQRMode
    reference: EquilibriumReference
    lqr: LQROutput | None


class HybridLQRController:
    def __init__(
        self,
        swing_up: EnergyShapingController,
        lqr: MovingBoardLQR,
        planner: GravityEquilibriumPlanner | None = None,
        config: HybridLQRConfig | None = None,
    ) -> None:
        self.swing_up = swing_up
        self.lqr = lqr
        self.planner = planner or GravityEquilibriumPlanner()
        self.config = config or HybridLQRConfig()
        self.mode = LQRMode.SWING_UP
        self.capture_count = 0

    def reset(self, state: FurutaState) -> None:
        self.mode = LQRMode.SWING_UP
        self.capture_count = 0
        self.swing_up.reset(state.time)
        self.lqr.reset(0.0)
        self.planner.reset(0.0)

    def command(self, state: FurutaState) -> HybridLQROutput:
        c = self.config
        reference = self.planner.update(state.board_roll, state.board_pitch)
        error = self.lqr.error_state(state, reference)
        if abs(state.phi) >= np.deg2rad(c.hard_arm_limit_deg):
            self.mode = LQRMode.SAFE
            return HybridLQROutput(0.0, self.mode, reference, None)

        if self.mode == LQRMode.SWING_UP:
            inside = (
                abs(error[1]) < np.deg2rad(c.capture_angle_deg)
                and abs(error[3]) < c.capture_pole_rate
                and abs(error[2]) < c.capture_arm_rate
            )
            self.capture_count = self.capture_count + 1 if inside else 0
            if self.capture_count >= c.capture_confirm_steps:
                self.mode = LQRMode.LQR_BALANCE
                self.lqr.reset(0.0)

        if self.mode == LQRMode.LQR_BALANCE:
            if abs(error[1]) > np.deg2rad(c.exit_angle_deg):
                self.mode = LQRMode.SWING_UP
                self.capture_count = 0
                self.swing_up.reset(state.time)
            else:
                output = self.lqr.command(state, reference)
                return HybridLQROutput(output.voltage, self.mode, reference, output)

        if self.mode == LQRMode.SWING_UP:
            proxy = replace(
                state,
                phi=error[0],
                theta=error[1],
                phi_dot=error[2],
                theta_dot=error[3],
            )
            return HybridLQROutput(
                self.swing_up.command(proxy), self.mode, reference, None
            )
        return HybridLQROutput(0.0, self.mode, reference, None)


def make_hanging_start_lqr_controller(
    model: DiscreteModel | None = None,
) -> HybridLQRController:
    """Return the validated nominal hanging-start controller configuration."""
    swing_up = EnergyShapingController(
        EnergyShapingConfig(
            energy_gain=2500.0,
            midrange_energy_gain=2500.0,
            arm_rate_gain=0.08,
            kick_voltage=2.0,
            kick_seconds=0.10,
        )
    )
    return HybridLQRController(
        swing_up,
        MovingBoardLQR(model or identify_upright_model()),
    )
