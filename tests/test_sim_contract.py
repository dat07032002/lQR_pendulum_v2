from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from furuta_control import FurutaSim  # noqa: E402


class TestSimulationContract(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = FurutaSim()

    def test_timing(self) -> None:
        self.assertAlmostEqual(float(self.sim.model.opt.timestep), 0.001)
        self.assertAlmostEqual(self.sim.control_dt, 0.005)
        self.assertEqual(self.sim.substeps, 5)

    def test_upright_and_hanging_geometry(self) -> None:
        self.assertAlmostEqual(self.sim.reset(theta=0.0).true_up, 1.0, places=9)
        self.assertAlmostEqual(self.sim.reset(theta=np.pi).true_up, -1.0, places=9)

    def test_voltage_clipping(self) -> None:
        state = self.sim.reset(theta=np.pi)
        state = self.sim.step(100.0)
        self.assertAlmostEqual(state.motor_voltage, self.sim.voltage_limit)

    def test_positive_voltage_rotates_arm_positive(self) -> None:
        self.sim.reset(theta=np.pi)
        for _ in range(10):
            state = self.sim.step(1.0)
        self.assertGreater(state.phi_dot, 0.0)

    def test_upright_is_open_loop_unstable(self) -> None:
        self.sim.reset(theta=np.deg2rad(1.0))
        initial = abs(self.sim.state().theta)
        for _ in range(int(0.25 / self.sim.control_dt)):
            state = self.sim.step(0.0)
        self.assertGreater(abs(state.theta), initial)

    def test_board_geometry_depends_on_arm_azimuth(self) -> None:
        s0 = self.sim.reset(
            phi=0.0,
            theta=np.deg2rad(8.0),
            board_roll=np.deg2rad(10.0),
            board_pitch=np.deg2rad(-7.0),
        )
        s90 = self.sim.reset(
            phi=np.deg2rad(90.0),
            theta=np.deg2rad(8.0),
            board_roll=np.deg2rad(10.0),
            board_pitch=np.deg2rad(-7.0),
        )
        self.assertFalse(np.isclose(s0.true_vertical_error, s90.true_vertical_error))


if __name__ == "__main__":
    unittest.main()
