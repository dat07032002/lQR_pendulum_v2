"""New IMU-aware moving-equilibrium LQR designed from the independent plant."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import scipy.linalg

from .model import DiscreteModel
from .sim import FurutaState, wrap_to_pi


def board_rotation(roll: float, pitch: float) -> np.ndarray:
    """World-from-board rotation for the XML's outer-roll, inner-pitch gimbal."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    return rx @ ry


@dataclass(frozen=True)
class EquilibriumReference:
    phi: float
    theta: float
    phi_dot: float
    theta_dot: float
    reachable_true_up: float


@dataclass(frozen=True)
class EquilibriumPlannerConfig:
    dt: float = 0.005
    # The existing mounting+tare characterization allows up to 1 deg per
    # roll/pitch axis. Stay at cable center until measured tilt exceeds that
    # combined level uncertainty.
    level_deadband_deg: float = 1.5
    arm_reference_rate_limit_deg_s: float = 30.0
    arm_reference_limit_deg: float = 120.0
    reference_rate_filter: float = 0.25


class GravityEquilibriumPlanner:
    """Plan the closest gravity-upright configuration using IMU roll/pitch only.

    A 1-DOF pendulum can align exactly with gravity only when its hinge axis is
    horizontal. The arm azimuth is therefore part of the equilibrium.
    """

    def __init__(self, config: EquilibriumPlannerConfig | None = None) -> None:
        self.config = config or EquilibriumPlannerConfig()
        self.phi_ref = 0.0
        self.theta_ref = 0.0
        self.phi_rate = 0.0
        self.theta_rate = 0.0
        self.initialized = False

    def reset(self, arm_reference: float = 0.0) -> None:
        self.phi_ref = float(arm_reference)
        self.theta_ref = 0.0
        self.phi_rate = 0.0
        self.theta_rate = 0.0
        self.initialized = False

    @staticmethod
    def _unwrap_near(angle: float, reference: float) -> float:
        return reference + wrap_to_pi(angle - reference)

    def update(self, roll: float, pitch: float) -> EquilibriumReference:
        c = self.config
        world_up_board = board_rotation(roll, pitch).T @ np.array([0.0, 0.0, 1.0])
        horizontal = world_up_board[:2]
        tilt_projection = float(np.linalg.norm(horizontal))
        level_deadband = np.sin(np.deg2rad(c.level_deadband_deg))

        if tilt_projection <= level_deadband:
            phi_target = self._unwrap_near(0.0, self.phi_ref)
        else:
            gravity_azimuth = float(np.arctan2(horizontal[1], horizontal[0]))
            raw = gravity_azimuth + np.pi / 2.0
            limit = np.deg2rad(c.arm_reference_limit_deg)
            # Reversing the hinge axis and the pole deflection describes the
            # same vertical direction.  Select that equivalent branch inside
            # the cable-safe reference interval instead of accumulating turns.
            candidates = [
                raw + k * np.pi
                for k in range(-4, 5)
                if -limit <= raw + k * np.pi <= limit
            ]
            if not candidates:
                candidates = [float(np.clip(raw, -limit, limit))]
            phi_target = min(candidates, key=lambda value: abs(value - self.phi_ref))

        max_delta = np.deg2rad(c.arm_reference_rate_limit_deg_s) * c.dt
        new_phi = self.phi_ref + float(np.clip(phi_target - self.phi_ref, -max_delta, max_delta))

        hinge_axis = np.array([-np.cos(new_phi), -np.sin(new_phi), 0.0])
        projected_up = world_up_board - hinge_axis * float(hinge_axis @ world_up_board)
        reachable = float(np.linalg.norm(projected_up))
        if reachable < 1e-9:
            new_theta = self.theta_ref
        else:
            projected_up /= reachable
            board_up = np.array([0.0, 0.0, 1.0])
            new_theta = float(
                np.arctan2(
                    hinge_axis @ np.cross(board_up, projected_up),
                    board_up @ projected_up,
                )
            )

        if self.initialized:
            raw_phi_rate = (new_phi - self.phi_ref) / c.dt
            raw_theta_rate = wrap_to_pi(new_theta - self.theta_ref) / c.dt
            a = c.reference_rate_filter
            self.phi_rate = (1.0 - a) * self.phi_rate + a * raw_phi_rate
            self.theta_rate = (1.0 - a) * self.theta_rate + a * raw_theta_rate
        else:
            self.phi_rate = 0.0
            self.theta_rate = 0.0
            self.initialized = True

        self.phi_ref = new_phi
        self.theta_ref = new_theta
        return EquilibriumReference(
            phi=new_phi,
            theta=new_theta,
            phi_dot=self.phi_rate,
            theta_dot=self.theta_rate,
            reachable_true_up=reachable,
        )


@dataclass(frozen=True)
class LQRConfig:
    q_arm: float = 100.0
    q_pole: float = 200.0
    q_arm_rate: float = 0.5
    q_pole_rate: float = 5.0
    q_arm_integral: float = 10.0
    r_voltage: float = 0.50
    voltage_limit: float = 8.5
    voltage_slew_per_tick: float = 1.0
    arm_integral_limit: float = 2.0


@dataclass(frozen=True)
class LQROutput:
    voltage: float
    error: np.ndarray
    reference: EquilibriumReference


class MovingBoardLQR:
    def __init__(self, model: DiscreteModel, config: LQRConfig | None = None) -> None:
        self.model = model
        self.config = config or LQRConfig()
        c = self.config
        # Integral augmentation rejects the constant gravity torque that appears
        # about the arm axis when the board is tilted.  Integrating only arm
        # position avoids adding two competing integrators to a SISO plant.
        A = np.block(
            [
                [model.A, np.zeros((4, 1))],
                [np.array([[model.dt, 0.0, 0.0, 0.0]]), np.ones((1, 1))],
            ]
        )
        B = np.vstack([model.B, [[0.0]]])
        Q = np.diag(
            [c.q_arm, c.q_pole, c.q_arm_rate, c.q_pole_rate, c.q_arm_integral]
        )
        R = np.array([[c.r_voltage]])
        P = scipy.linalg.solve_discrete_are(A, B, Q, R)
        self.K = np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)
        self.last_voltage = 0.0
        self.arm_integral = 0.0

    def reset(self, voltage: float = 0.0) -> None:
        self.last_voltage = float(voltage)
        self.arm_integral = 0.0

    @staticmethod
    def error_state(state: FurutaState, reference: EquilibriumReference) -> np.ndarray:
        return np.array(
            [
                # The arm coordinate is deliberately not wrapped: equivalent
                # azimuths are not equivalent to a wired mechanism because a
                # full revolution consumes cable travel.
                state.phi - reference.phi,
                wrap_to_pi(state.theta - reference.theta),
                state.phi_dot - reference.phi_dot,
                state.theta_dot - reference.theta_dot,
            ],
            dtype=float,
        )

    def command(self, state: FurutaState, reference: EquilibriumReference) -> LQROutput:
        c = self.config
        error = self.error_state(state, reference)
        self.arm_integral = float(
            np.clip(
                self.arm_integral + self.model.dt * error[0],
                -c.arm_integral_limit,
                c.arm_integral_limit,
            )
        )
        augmented_error = np.append(error, self.arm_integral)
        raw = float(-(self.K @ augmented_error.reshape(-1, 1))[0, 0])
        voltage = float(
            np.clip(
                raw,
                self.last_voltage - c.voltage_slew_per_tick,
                self.last_voltage + c.voltage_slew_per_tick,
            )
        )
        voltage = float(np.clip(voltage, -c.voltage_limit, c.voltage_limit))
        self.last_voltage = voltage
        return LQROutput(voltage=voltage, error=error, reference=reference)
