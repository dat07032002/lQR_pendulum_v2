"""MuJoCo plant wrapper with an explicit controller-facing state contract."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np


CONTROL_DT = 0.005
DEFAULT_VOLTAGE_LIMIT = 8.5


def wrap_to_pi(angle: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return float((angle + np.pi) % (2.0 * np.pi) - np.pi)


@dataclass(frozen=True)
class FurutaState:
    time: float
    phi: float
    theta: float
    phi_dot: float
    theta_dot: float
    board_roll: float
    board_pitch: float
    board_roll_rate: float
    board_pitch_rate: float
    true_up: float
    true_vertical_error: float
    motor_voltage: float


class FurutaSim:
    """Nonlinear validation plant.

    Public theta is zero at upright. MuJoCo's pole joint is zero at hanging, so
    q_pole = theta + pi. Board angles/rates are the ideal IMU truth signals;
    noise, sample-and-hold, and latency will be layered on later.
    """

    def __init__(
        self,
        model_path: str | Path | None = None,
        control_dt: float = CONTROL_DT,
        voltage_limit: float = DEFAULT_VOLTAGE_LIMIT,
    ) -> None:
        root = Path(__file__).resolve().parents[2]
        path = Path(model_path) if model_path else root / "models" / "furuta_board.xml"
        self.model = mujoco.MjModel.from_xml_path(str(path))
        self.data = mujoco.MjData(self.model)
        self.control_dt = float(control_dt)
        ratio = self.control_dt / float(self.model.opt.timestep)
        self.substeps = int(round(ratio))
        if self.substeps < 1 or not np.isclose(self.substeps, ratio, atol=1e-12):
            raise ValueError("control_dt must be an integer multiple of the MuJoCo timestep")

        self.voltage_limit = float(voltage_limit)
        self.joint = {
            name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in ("arm", "pole", "board_roll", "board_pitch")
        }
        self.qpos = {name: int(self.model.jnt_qposadr[jid]) for name, jid in self.joint.items()}
        self.qvel = {name: int(self.model.jnt_dofadr[jid]) for name, jid in self.joint.items()}
        self.actuator = {
            name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            for name in ("motor_voltage", "roll_servo", "pitch_servo")
        }
        self.body_pole = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "pole"
        )
        self.site_tip = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, "pole_tip"
        )
        self.model.actuator_ctrlrange[self.actuator["motor_voltage"]] = (
            -self.voltage_limit,
            self.voltage_limit,
        )
        self.last_voltage = 0.0
        self.nominal = {
            "motor_gear": float(
                self.model.actuator_gear[self.actuator["motor_voltage"], 0]
            ),
            "arm_damping": float(self.model.dof_damping[self.qvel["arm"]]),
            "pole_damping": float(self.model.dof_damping[self.qvel["pole"]]),
            "arm_friction": float(self.model.dof_frictionloss[self.qvel["arm"]]),
            "pole_friction": float(self.model.dof_frictionloss[self.qvel["pole"]]),
        }
        self.reset()

    def randomize_dynamics(self, seed: int) -> dict[str, float]:
        """Apply a modest independent validation draw around measured parameters."""
        rng = np.random.default_rng(seed)
        factors = {
            "motor_gear": float(rng.uniform(0.85, 1.15)),
            "arm_damping": float(rng.uniform(0.70, 1.30)),
            "pole_damping": float(rng.uniform(0.70, 1.30)),
            "arm_friction": float(rng.uniform(0.80, 1.20)),
            "pole_friction": float(rng.uniform(0.70, 1.30)),
        }
        self.model.actuator_gear[self.actuator["motor_voltage"], 0] = (
            self.nominal["motor_gear"] * factors["motor_gear"]
        )
        self.model.dof_damping[self.qvel["arm"]] = (
            self.nominal["arm_damping"] * factors["arm_damping"]
        )
        self.model.dof_damping[self.qvel["pole"]] = (
            self.nominal["pole_damping"] * factors["pole_damping"]
        )
        self.model.dof_frictionloss[self.qvel["arm"]] = (
            self.nominal["arm_friction"] * factors["arm_friction"]
        )
        self.model.dof_frictionloss[self.qvel["pole"]] = (
            self.nominal["pole_friction"] * factors["pole_friction"]
        )
        return factors

    def reset(
        self,
        *,
        phi: float = 0.0,
        theta: float = np.pi,
        phi_dot: float = 0.0,
        theta_dot: float = 0.0,
        board_roll: float = 0.0,
        board_pitch: float = 0.0,
    ) -> FurutaState:
        """Reset state. theta=0 is upright; theta=pi is hanging."""
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.qpos["arm"]] = float(phi)
        self.data.qpos[self.qpos["pole"]] = float(theta + np.pi)
        self.data.qpos[self.qpos["board_roll"]] = float(board_roll)
        self.data.qpos[self.qpos["board_pitch"]] = float(board_pitch)
        self.data.qvel[self.qvel["arm"]] = float(phi_dot)
        self.data.qvel[self.qvel["pole"]] = float(theta_dot)
        self.data.ctrl[:] = 0.0
        self.data.ctrl[self.actuator["roll_servo"]] = float(board_roll)
        self.data.ctrl[self.actuator["pitch_servo"]] = float(board_pitch)
        self.last_voltage = 0.0
        mujoco.mj_forward(self.model, self.data)
        return self.state()

    def pole_direction_world(self) -> np.ndarray:
        pivot = self.data.xpos[self.body_pole]
        tip = self.data.site_xpos[self.site_tip]
        direction = np.asarray(tip - pivot, dtype=float)
        return direction / np.linalg.norm(direction)

    def state(self) -> FurutaState:
        pole_direction = self.pole_direction_world()
        true_up = float(np.clip(pole_direction[2], -1.0, 1.0))
        return FurutaState(
            time=float(self.data.time),
            phi=float(self.data.qpos[self.qpos["arm"]]),
            theta=wrap_to_pi(float(self.data.qpos[self.qpos["pole"]]) - np.pi),
            phi_dot=float(self.data.qvel[self.qvel["arm"]]),
            theta_dot=float(self.data.qvel[self.qvel["pole"]]),
            board_roll=float(self.data.qpos[self.qpos["board_roll"]]),
            board_pitch=float(self.data.qpos[self.qpos["board_pitch"]]),
            board_roll_rate=float(self.data.qvel[self.qvel["board_roll"]]),
            board_pitch_rate=float(self.data.qvel[self.qvel["board_pitch"]]),
            true_up=true_up,
            true_vertical_error=float(np.arccos(true_up)),
            motor_voltage=self.last_voltage,
        )

    def step(
        self,
        voltage: float,
        *,
        board_roll_reference: float | None = None,
        board_pitch_reference: float | None = None,
    ) -> FurutaState:
        voltage = float(np.clip(voltage, -self.voltage_limit, self.voltage_limit))
        self.data.ctrl[self.actuator["motor_voltage"]] = voltage
        if board_roll_reference is not None:
            self.data.ctrl[self.actuator["roll_servo"]] = float(board_roll_reference)
        if board_pitch_reference is not None:
            self.data.ctrl[self.actuator["pitch_servo"]] = float(board_pitch_reference)
        for _ in range(self.substeps):
            mujoco.mj_step(self.model, self.data)
        self.last_voltage = voltage
        return self.state()
