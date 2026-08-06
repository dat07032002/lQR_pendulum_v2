"""Validate hanging-start swing-up and LQR balance under IMU-measured board motion."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from furuta_control import (  # noqa: E402
    CharacterizedIO,
    FurutaSim,
    LQRMode,
    make_hanging_start_lqr_controller,
)


def board_profile(name: str, time_s: float) -> tuple[float, float]:
    """Return board position commands; the controller receives only measured state."""
    if time_s < 1.0:
        return 0.0, 0.0
    elapsed = time_s - 1.0
    if name.startswith("static"):
        blend = 0.5 - 0.5 * np.cos(np.pi * np.clip(elapsed / 3.0, 0.0, 1.0))
        if name == "static_roll_10":
            return np.deg2rad(10.0) * blend, 0.0
        if name == "static_pitch_10":
            return 0.0, np.deg2rad(10.0) * blend
        return np.deg2rad(10.0) * blend, np.deg2rad(-10.0) * blend
    if name == "sine_roll":
        return np.deg2rad(8.0) * np.sin(2.0 * np.pi * 0.15 * elapsed), 0.0
    if name == "sine_two_axis_fast":
        ramp = 0.5 - 0.5 * np.cos(np.pi * np.clip(elapsed / 2.0, 0.0, 1.0))
        return (
            ramp * np.deg2rad(10.0) * np.sin(2.0 * np.pi * 0.20 * elapsed),
            ramp * np.deg2rad(10.0) * np.sin(2.0 * np.pi * 0.26 * elapsed + 0.5),
        )
    return (
        np.deg2rad(7.0) * np.sin(2.0 * np.pi * 0.10 * elapsed),
        np.deg2rad(5.0) * np.sin(2.0 * np.pi * 0.13 * elapsed + 0.5),
    )


def run_trial(profile: str, duration_s: float = 12.0) -> tuple[dict, list[dict]]:
    sim = FurutaSim()
    hardware_io = CharacterizedIO(seed=0)
    controller = make_hanging_start_lqr_controller()
    true_state = sim.reset(theta=np.pi)
    state = hardware_io.reset(true_state)
    controller.reset(state)
    rows: list[dict] = []
    capture_time = None

    for _ in range(int(duration_s / sim.control_dt)):
        roll_command, pitch_command = board_profile(profile, state.time)
        output = controller.command(state)
        applied_voltage = hardware_io.apply_voltage(output.voltage)
        true_state = sim.step(
            applied_voltage,
            board_roll_reference=roll_command,
            board_pitch_reference=pitch_command,
        )
        state = hardware_io.measure(true_state)
        if capture_time is None and output.mode == LQRMode.LQR_BALANCE:
            capture_time = state.time
        rows.append(
            {
                "time_s": state.time,
                "mode": output.mode.value,
                "true_vertical_error_deg": np.rad2deg(state.true_vertical_error),
                "arm_deg": np.rad2deg(state.phi),
                "pole_deg": np.rad2deg(state.theta),
                "board_roll_deg": np.rad2deg(state.board_roll),
                "board_pitch_deg": np.rad2deg(state.board_pitch),
                "arm_reference_deg": np.rad2deg(output.reference.phi),
                "pole_reference_deg": np.rad2deg(output.reference.theta),
                "voltage_v": output.voltage,
                "applied_voltage_v": applied_voltage,
            }
        )
        if output.mode == LQRMode.SAFE:
            break

    final = [row for row in rows if row["time_s"] >= rows[-1]["time_s"] - 2.0]
    errors = np.array([row["true_vertical_error_deg"] for row in final])
    max_arm = max(abs(row["arm_deg"]) for row in rows)
    occupancy = float(np.mean(errors < 10.0))
    summary = {
        "profile": profile,
        "success": bool(
            controller.mode == LQRMode.LQR_BALANCE
            and capture_time is not None
            and occupancy >= 0.90
            and max_arm < controller.config.hard_arm_limit_deg
        ),
        "capture_time_s": capture_time,
        "final_mode": controller.mode.value,
        "final_vertical_rms_deg": float(np.sqrt(np.mean(errors**2))),
        "final_vertical_p95_deg": float(np.percentile(errors, 95)),
        "final_under_10deg_fraction": occupancy,
        "max_abs_arm_deg": float(max_arm),
    }
    return summary, rows


def write_trial(output_dir: Path, summary: dict, rows: list[dict]) -> None:
    folder = output_dir / summary["profile"]
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    with (folder / "trace.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    time = np.array([row["time_s"] for row in rows])
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    axes[0].plot(time, [row["true_vertical_error_deg"] for row in rows])
    axes[0].axhline(10.0, color="tab:red", linestyle="--", linewidth=0.8)
    axes[0].set_ylabel("vertical error [deg]")
    axes[1].plot(time, [row["board_roll_deg"] for row in rows], label="roll")
    axes[1].plot(time, [row["board_pitch_deg"] for row in rows], label="pitch")
    axes[1].set_ylabel("board IMU [deg]")
    axes[1].legend()
    axes[2].plot(time, [row["arm_deg"] for row in rows], label="arm")
    axes[2].plot(time, [row["arm_reference_deg"] for row in rows], label="reference")
    axes[2].set_ylabel("arm [deg]")
    axes[2].set_xlabel("time [s]")
    axes[2].legend()
    fig.suptitle(f"Moving-board LQR: {summary['profile']} | success={summary['success']}")
    fig.tight_layout()
    fig.savefig(folder / "trace.png", dpi=160)
    plt.close(fig)


def main() -> None:
    profiles = [
        "static_roll_10",
        "static_pitch_10",
        "static_roll_10_pitch_-10",
        "sine_roll",
        "sine_two_axis",
        "sine_two_axis_fast",
    ]
    parser = argparse.ArgumentParser()
    parser.add_argument("--profile", choices=["all", *profiles], default="all")
    parser.add_argument("--duration-s", type=float, default=12.0)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "artifacts" / "moving_board_lqr")
    args = parser.parse_args()
    selected = profiles if args.profile == "all" else [args.profile]
    summaries = []
    for profile in selected:
        summary, rows = run_trial(profile, args.duration_s)
        write_trial(args.output_dir, summary, rows)
        summaries.append(summary)
        print(json.dumps(summary, indent=2))
    (args.output_dir / "summary.json").write_text(
        json.dumps(summaries, indent=2), encoding="utf-8"
    )
    raise SystemExit(0 if all(item["success"] for item in summaries) else 1)


if __name__ == "__main__":
    main()
