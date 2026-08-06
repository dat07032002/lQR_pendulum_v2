"""Interactive MuJoCo viewer for energy swing-up and moving-board LQR balance."""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from furuta_control import (  # noqa: E402
    CharacterizedIO,
    FurutaSim,
    LQRMode,
    make_hanging_start_lqr_controller,
)


def board_profile(name: str, elapsed: float) -> tuple[float, float]:
    """Board command after the controller has captured and settled."""
    if elapsed <= 0.0 or name == "stationary":
        return 0.0, 0.0
    if name.startswith("static"):
        blend = 0.5 - 0.5 * np.cos(np.pi * np.clip(elapsed / 3.0, 0.0, 1.0))
        if name == "static-roll":
            return np.deg2rad(10.0) * blend, 0.0
        if name == "static-pitch":
            return 0.0, np.deg2rad(10.0) * blend
        return np.deg2rad(10.0) * blend, np.deg2rad(-10.0) * blend
    if name == "sine-roll":
        return np.deg2rad(8.0) * np.sin(2.0 * np.pi * 0.15 * elapsed), 0.0
    if name == "sine-two-axis-fast":
        ramp = 0.5 - 0.5 * np.cos(np.pi * np.clip(elapsed / 2.0, 0.0, 1.0))
        return (
            ramp * np.deg2rad(10.0) * np.sin(2.0 * np.pi * 0.20 * elapsed),
            ramp * np.deg2rad(10.0) * np.sin(2.0 * np.pi * 0.26 * elapsed + 0.5),
        )
    return (
        np.deg2rad(7.0) * np.sin(2.0 * np.pi * 0.10 * elapsed),
        np.deg2rad(5.0) * np.sin(2.0 * np.pi * 0.13 * elapsed + 0.5),
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--profile",
        choices=(
            "stationary",
            "static-roll",
            "static-pitch",
            "static-both",
            "sine-roll",
            "sine-two-axis",
            "sine-two-axis-fast",
        ),
        default="sine-two-axis",
    )
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--motion-delay-s", type=float, default=0.35)
    parser.add_argument("--realtime-factor", type=float, default=1.0)
    args = parser.parse_args()

    sim = FurutaSim()
    hardware_io = CharacterizedIO(seed=args.seed)
    controller = make_hanging_start_lqr_controller()
    true_state = sim.reset(theta=np.pi)
    measured_state = hardware_io.reset(true_state)
    controller.reset(measured_state)
    captured_at: float | None = None
    wall_start = time.perf_counter()

    with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
        viewer.cam.lookat[:] = np.array([0.0, 0.0, 0.10])
        viewer.cam.distance = 0.55
        viewer.cam.azimuth = 135.0
        viewer.cam.elevation = -18.0

        while viewer.is_running():
            tick_start = time.perf_counter()
            output = controller.command(measured_state)
            if captured_at is None and output.mode == LQRMode.LQR_BALANCE:
                captured_at = true_state.time

            motion_elapsed = (
                0.0
                if captured_at is None
                else true_state.time - captured_at - args.motion_delay_s
            )
            roll_ref, pitch_ref = board_profile(args.profile, motion_elapsed)
            applied_voltage = hardware_io.apply_voltage(output.voltage)
            true_state = sim.step(
                applied_voltage,
                board_roll_reference=roll_ref,
                board_pitch_reference=pitch_ref,
            )
            measured_state = hardware_io.measure(true_state)

            viewer.user_scn.ngeom = 0
            viewer.sync()
            if output.mode == LQRMode.SAFE:
                print(
                    f"SAFE stop at t={true_state.time:.3f}s, "
                    f"arm={np.rad2deg(true_state.phi):.1f}deg"
                )
                break

            target_tick = sim.control_dt / max(args.realtime_factor, 1e-6)
            remaining = target_tick - (time.perf_counter() - tick_start)
            if remaining > 0.0:
                time.sleep(remaining)

    simulated = true_state.time
    wall = time.perf_counter() - wall_start
    print(
        f"closed | profile={args.profile} | simulated={simulated:.2f}s | "
        f"wall={wall:.2f}s | mode={controller.mode.value}"
    )


if __name__ == "__main__":
    main()
