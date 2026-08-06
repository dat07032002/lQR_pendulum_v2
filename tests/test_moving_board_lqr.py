from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from furuta_control import (  # noqa: E402
    CharacterizedIO,
    EquilibriumPlannerConfig,
    FurutaSim,
    GravityEquilibriumPlanner,
    LQRMode,
    make_hanging_start_lqr_controller,
)


class TestMovingBoardLQR(unittest.TestCase):
    def test_planned_equilibrium_is_world_vertical(self) -> None:
        planner = GravityEquilibriumPlanner(
            EquilibriumPlannerConfig(arm_reference_rate_limit_deg_s=1.0e6)
        )
        reference = planner.update(np.deg2rad(10.0), np.deg2rad(-7.0))
        sim = FurutaSim()
        state = sim.reset(
            phi=reference.phi,
            theta=reference.theta,
            board_roll=np.deg2rad(10.0),
            board_pitch=np.deg2rad(-7.0),
        )
        self.assertLess(np.rad2deg(state.true_vertical_error), 1e-5)
        self.assertGreater(reference.reachable_true_up, 1.0 - 1e-9)

    def test_hanging_start_balances_during_roll_ramp(self) -> None:
        sim = FurutaSim()
        hardware_io = CharacterizedIO(seed=0)
        controller = make_hanging_start_lqr_controller()
        true_state = sim.reset(theta=np.pi)
        state = hardware_io.reset(true_state)
        controller.reset(state)
        final_errors = []
        max_arm_deg = 0.0
        for _ in range(int(7.0 / sim.control_dt)):
            elapsed = max(state.time - 1.0, 0.0)
            blend = 0.5 - 0.5 * np.cos(
                np.pi * np.clip(elapsed / 3.0, 0.0, 1.0)
            )
            output = controller.command(state)
            true_state = sim.step(
                hardware_io.apply_voltage(output.voltage),
                board_roll_reference=np.deg2rad(10.0) * blend,
                board_pitch_reference=0.0,
            )
            state = hardware_io.measure(true_state)
            max_arm_deg = max(max_arm_deg, abs(np.rad2deg(true_state.phi)))
            if true_state.time >= 6.0:
                final_errors.append(np.rad2deg(true_state.true_vertical_error))

        self.assertEqual(controller.mode, LQRMode.LQR_BALANCE)
        self.assertGreater(np.mean(np.array(final_errors) < 10.0), 0.90)
        self.assertLess(max_arm_deg, controller.config.hard_arm_limit_deg)


if __name__ == "__main__":
    unittest.main()
