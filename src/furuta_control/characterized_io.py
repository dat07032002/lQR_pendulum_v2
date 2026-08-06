"""Measured/characterized hardware I/O effects reused from the successful RL project."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace

import numpy as np

from .sim import FurutaState


@dataclass(frozen=True)
class CharacterizedIOConfig:
    control_dt: float = 0.005
    action_delay_steps: int = 1
    actuator_lag_tau_s: float = 0.006
    encoder_rate_filter_alpha: float = 0.50
    imu_report_hz: float = 100.0
    imu_gyro_latency_s: float = 0.0037
    imu_orientation_extra_latency_s: tuple[float, float] = (0.002, 0.003)
    imu_orientation_noise_deg: float = 0.012
    imu_mounting_error_deg: float = 0.5
    imu_tare_error_deg: float = 0.5


class CharacterizedIO:
    """Apply the already characterized sensor and actuator chain.

    Values match ``sysid.json``, ``rl/bno086.py``, and the deployed firmware:
    one 5 ms action-delay step, alpha=0.5 encoder-rate filters, a 100 Hz IMU,
    and the existing BNO086 orientation latency/error model.  The 6 ms motor
    lag is the midpoint of the existing 3--9 ms hardware robustness range.
    """

    def __init__(
        self, config: CharacterizedIOConfig | None = None, *, seed: int = 0
    ) -> None:
        self.config = config or CharacterizedIOConfig()
        self.rng = np.random.default_rng(seed)
        self._commands: deque[float] = deque()
        self._pending_imu: deque[tuple[float, float, float]] = deque()
        self._next_imu_sample = 0.0
        self._roll = 0.0
        self._pitch = 0.0
        self._phi_rate = 0.0
        self._theta_rate = 0.0
        self._applied_voltage = 0.0
        self._orientation_bias = np.zeros(2)

    def reset(self, true_state: FurutaState) -> FurutaState:
        c = self.config
        self._commands = deque([0.0] * c.action_delay_steps)
        self._pending_imu.clear()
        self._next_imu_sample = true_state.time
        self._phi_rate = 0.0
        self._theta_rate = 0.0
        self._applied_voltage = 0.0
        bias_bound = np.deg2rad(c.imu_mounting_error_deg + c.imu_tare_error_deg)
        self._orientation_bias = self.rng.uniform(-bias_bound, bias_bound, size=2)
        self._roll = true_state.board_roll + self._orientation_bias[0]
        self._pitch = true_state.board_pitch + self._orientation_bias[1]
        return self.measure(true_state)

    def apply_voltage(self, commanded_voltage: float) -> float:
        """Return voltage reaching the MuJoCo motor after delay and motor lag."""
        c = self.config
        self._commands.append(float(commanded_voltage))
        delayed = self._commands.popleft()
        if c.actuator_lag_tau_s > 0.0:
            alpha = c.control_dt / (c.actuator_lag_tau_s + c.control_dt)
            self._applied_voltage += alpha * (delayed - self._applied_voltage)
        else:
            self._applied_voltage = delayed
        return self._applied_voltage

    def measure(self, true_state: FurutaState) -> FurutaState:
        """Return the state available to the controller at this control tick."""
        c = self.config
        a = c.encoder_rate_filter_alpha
        self._phi_rate = (1.0 - a) * self._phi_rate + a * true_state.phi_dot
        self._theta_rate = (1.0 - a) * self._theta_rate + a * true_state.theta_dot

        period = 1.0 / c.imu_report_hz
        while true_state.time + 1e-12 >= self._next_imu_sample:
            noise = self.rng.normal(
                0.0, np.deg2rad(c.imu_orientation_noise_deg), size=2
            )
            latency = c.imu_gyro_latency_s + self.rng.uniform(
                *c.imu_orientation_extra_latency_s
            )
            self._pending_imu.append(
                (
                    self._next_imu_sample + latency,
                    true_state.board_roll + self._orientation_bias[0] + noise[0],
                    true_state.board_pitch + self._orientation_bias[1] + noise[1],
                )
            )
            self._next_imu_sample += period

        while self._pending_imu and self._pending_imu[0][0] <= true_state.time:
            _, self._roll, self._pitch = self._pending_imu.popleft()

        return replace(
            true_state,
            phi_dot=self._phi_rate,
            theta_dot=self._theta_rate,
            board_roll=self._roll,
            board_pitch=self._pitch,
            motor_voltage=self._applied_voltage,
        )
