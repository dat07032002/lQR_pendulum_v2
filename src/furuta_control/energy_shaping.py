"""Energy-based swing-up for the voltage-driven Furuta pendulum."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .sim import FurutaState


@dataclass(frozen=True)
class EnergyShapingConfig:
    pole_inertia: float = 4.8709e-5
    pole_mass: float = 0.027
    pole_com: float = 0.0375
    gravity: float = 9.81
    energy_gain: float = 3200.0
    midrange_energy_gain: float = 4000.0
    midrange_min_angle_deg: float = 35.0
    midrange_max_angle_deg: float = 105.0
    phase_rate_scale: float = 0.5
    arm_position_gain: float = 0.15
    arm_rate_gain: float = 0.04
    kick_voltage: float = 2.0
    kick_seconds: float = 0.125
    voltage_limit: float = 8.5


class EnergyShapingController:
    def __init__(self, config: EnergyShapingConfig | None = None) -> None:
        self.config = config or EnergyShapingConfig()
        self.started_at = 0.0
        self.active_energy_gain = self.config.energy_gain
        self._gain_selected = False

    @property
    def desired_energy(self) -> float:
        c = self.config
        return c.pole_mass * c.gravity * c.pole_com

    def reset(self, time: float = 0.0) -> None:
        self.started_at = float(time)
        self.active_energy_gain = self.config.energy_gain
        self._gain_selected = False

    def energy(self, state: FurutaState) -> float:
        c = self.config
        return (
            0.5 * c.pole_inertia * state.theta_dot**2
            + self.desired_energy * np.cos(state.theta)
        )

    def command(self, state: FurutaState) -> float:
        c = self.config
        if not self._gain_selected:
            initial_angle_deg = abs(float(np.rad2deg(state.theta)))
            if c.midrange_min_angle_deg <= initial_angle_deg <= c.midrange_max_angle_deg:
                self.active_energy_gain = c.midrange_energy_gain
            self._gain_selected = True
        if state.time - self.started_at < c.kick_seconds:
            direction = -1.0 if state.theta >= 0.0 else 1.0
            return direction * abs(c.kick_voltage)

        error = self.desired_energy - self.energy(state)
        phase = np.tanh(
            state.theta_dot * np.cos(state.theta) / c.phase_rate_scale
        )
        voltage = (
            -self.active_energy_gain * error * phase
            - c.arm_position_gain * state.phi
            - c.arm_rate_gain * state.phi_dot
        )
        return float(np.clip(voltage, -c.voltage_limit, c.voltage_limit))
