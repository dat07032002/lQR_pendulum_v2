"""Generate a deterministic MuJoCo model-contract report."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from furuta_control import FurutaSim  # noqa: E402


def main() -> None:
    sim = FurutaSim()

    upright = sim.reset(theta=0.0)
    hanging = sim.reset(theta=np.pi)

    sim.reset(theta=np.deg2rad(1.0))
    start_error = abs(sim.state().theta)
    for _ in range(int(0.25 / sim.control_dt)):
        state = sim.step(0.0)
    passive_error = abs(state.theta)

    sim.reset(theta=np.pi)
    for _ in range(10):
        driven = sim.step(1.0)

    tilted = {}
    for arm_deg in (0.0, 90.0):
        state = sim.reset(
            phi=np.deg2rad(arm_deg),
            theta=np.deg2rad(8.0),
            board_roll=np.deg2rad(10.0),
            board_pitch=np.deg2rad(-7.0),
        )
        tilted[f"arm_{arm_deg:.0f}_deg"] = {
            "true_up": state.true_up,
            "true_vertical_error_deg": np.rad2deg(state.true_vertical_error),
        }

    report = {
        "timing": {
            "physics_dt_s": float(sim.model.opt.timestep),
            "control_dt_s": sim.control_dt,
            "substeps": sim.substeps,
        },
        "limits": {"voltage_v": sim.voltage_limit},
        "geometry": {
            "upright_true_up": upright.true_up,
            "hanging_true_up": hanging.true_up,
            "tilted_board_with_8deg_hinge_deflection": tilted,
        },
        "open_loop_upright": {
            "initial_error_deg": np.rad2deg(start_error),
            "error_after_0p25s_deg": np.rad2deg(passive_error),
            "unstable_as_expected": passive_error > start_error,
        },
        "positive_voltage_from_hanging": {
            "voltage_v": driven.motor_voltage,
            "arm_rate_rad_s": driven.phi_dot,
            "pole_rate_rad_s": driven.theta_dot,
        },
    }

    failures = []
    if not np.isclose(upright.true_up, 1.0, atol=1e-9):
        failures.append("upright geometry")
    if not np.isclose(hanging.true_up, -1.0, atol=1e-9):
        failures.append("hanging geometry")
    if not report["open_loop_upright"]["unstable_as_expected"]:
        failures.append("open-loop upright instability")
    if driven.phi_dot <= 0.0:
        failures.append("positive voltage arm sign")

    report["status"] = "PASS" if not failures else "FAIL"
    report["failures"] = failures
    print(json.dumps(report, indent=2))
    if failures:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
