from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from furuta_control import (  # noqa: E402
    ControlMode,
    EnergyShapingController,
    FurutaSim,
    HybridController,
    LinearMPC,
    identify_upright_model,
)


class TestController(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.model = identify_upright_model()

    def test_identified_model_is_controllable(self) -> None:
        A, B = self.model.A, self.model.B
        matrix = np.hstack([np.linalg.matrix_power(A, i) @ B for i in range(4)])
        self.assertEqual(np.linalg.matrix_rank(matrix), 4)

    def test_mpc_respects_voltage_and_slew(self) -> None:
        mpc = LinearMPC(self.model)
        result = mpc.command(np.array([0.0, np.deg2rad(10.0), 0.0, 0.0]))
        self.assertTrue(result.success)
        self.assertLessEqual(abs(result.voltage), mpc.config.voltage_limit + 1e-9)
        self.assertLessEqual(abs(result.voltage), mpc.config.delta_voltage_limit + 1e-6)

    def test_exact_hanging_swings_up_and_balances(self) -> None:
        sim = FurutaSim()
        controller = HybridController(
            EnergyShapingController(), LinearMPC(self.model)
        )
        state = sim.reset(theta=np.pi)
        controller.reset(state.time)
        final_balanced_steps = 0
        for step in range(int(6.0 / sim.control_dt)):
            output = controller.command(state)
            state = sim.step(output.voltage)
            if step >= int(4.0 / sim.control_dt):
                final_balanced_steps += int(
                    abs(state.theta) < np.deg2rad(10.0)
                    and abs(state.theta_dot) < 4.0
                )
        self.assertEqual(controller.mode, ControlMode.MPC_BALANCE)
        self.assertGreaterEqual(final_balanced_steps, int(0.9 * 2.0 / sim.control_dt))
        self.assertLess(abs(state.theta), np.deg2rad(10.0))


if __name__ == "__main__":
    unittest.main()
