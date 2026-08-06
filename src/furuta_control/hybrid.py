"""Hybrid energy-shaping and MPC swing-up/balance supervisor."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

import numpy as np

from .energy_shaping import EnergyShapingController
from .model import balance_state
from .mpc import LinearMPC, MPCResult
from .sim import FurutaState


class ControlMode(str, Enum):
    SWING_UP = "swing_up"
    MPC_BALANCE = "mpc_balance"
    SAFE = "safe"


@dataclass(frozen=True)
class HybridConfig:
    capture_angle_deg: float = 20.0
    capture_pole_rate: float = 8.0
    capture_arm_rate: float = 20.0
    capture_confirm_steps: int = 2
    exit_angle_deg: float = 45.0
    hard_arm_limit_deg: float = 300.0
    mpc_period_steps: int = 2


@dataclass(frozen=True)
class HybridOutput:
    voltage: float
    mode: ControlMode
    mpc: MPCResult | None


class HybridController:
    def __init__(
        self,
        swing_up: EnergyShapingController,
        balance_mpc: LinearMPC,
        config: HybridConfig | None = None,
    ) -> None:
        self.swing_up = swing_up
        self.balance_mpc = balance_mpc
        self.config = config or HybridConfig()
        self.mode = ControlMode.SWING_UP
        self.capture_count = 0
        self.balance_step_count = 0
        self.held_voltage = 0.0

    def reset(self, time: float = 0.0) -> None:
        self.mode = ControlMode.SWING_UP
        self.capture_count = 0
        self.balance_step_count = 0
        self.held_voltage = 0.0
        self.swing_up.reset(time)
        self.balance_mpc.reset(0.0)

    def _inside_capture(self, state: FurutaState) -> bool:
        c = self.config
        return (
            abs(state.theta) < np.deg2rad(c.capture_angle_deg)
            and abs(state.theta_dot) < c.capture_pole_rate
            and abs(state.phi_dot) < c.capture_arm_rate
        )

    def command(self, state: FurutaState) -> HybridOutput:
        c = self.config
        if abs(state.phi) >= np.deg2rad(c.hard_arm_limit_deg):
            self.mode = ControlMode.SAFE
            return HybridOutput(0.0, self.mode, None)

        if self.mode == ControlMode.SWING_UP:
            if self._inside_capture(state):
                self.capture_count += 1
                if self.capture_count >= c.capture_confirm_steps:
                    self.mode = ControlMode.MPC_BALANCE
                    self.balance_mpc.reset(0.0)
                    self.balance_step_count = 0
                    self.held_voltage = 0.0
            else:
                self.capture_count = 0

        if self.mode == ControlMode.MPC_BALANCE:
            if abs(state.theta) > np.deg2rad(c.exit_angle_deg):
                self.mode = ControlMode.SWING_UP
                self.capture_count = 0
                self.swing_up.reset(state.time)
            else:
                if self.balance_step_count % c.mpc_period_steps == 0:
                    result = self.balance_mpc.command(balance_state(state))
                    if result.success:
                        self.held_voltage = result.voltage
                        self.balance_step_count += 1
                        return HybridOutput(result.voltage, self.mode, result)
                    self.mode = ControlMode.SAFE
                    return HybridOutput(0.0, self.mode, result)
                self.balance_step_count += 1
                return HybridOutput(self.held_voltage, self.mode, None)

        if self.mode == ControlMode.SWING_UP:
            return HybridOutput(self.swing_up.command(state), self.mode, None)
        return HybridOutput(0.0, self.mode, None)
