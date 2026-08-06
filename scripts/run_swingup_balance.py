"""Run and plot one MuJoCo energy-shaping -> MPC balance trial."""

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
    ControlMode,
    EnergyShapingController,
    FurutaSim,
    HybridController,
    LinearMPC,
    identify_upright_model,
)


def run_trial(
    initial_angle_deg: float,
    duration_s: float,
    *,
    initial_pole_rate: float = 0.0,
    initial_arm_deg: float = 0.0,
    initial_arm_rate: float = 0.0,
    dynamics_seed: int | None = None,
) -> tuple[dict, list[dict]]:
    sim = FurutaSim()
    dynamics_factors = sim.randomize_dynamics(dynamics_seed) if dynamics_seed is not None else None
    controller = HybridController(
        EnergyShapingController(), LinearMPC(identify_upright_model())
    )
    state = sim.reset(
        theta=np.deg2rad(initial_angle_deg),
        theta_dot=initial_pole_rate,
        phi=np.deg2rad(initial_arm_deg),
        phi_dot=initial_arm_rate,
    )
    controller.reset(state.time)
    rows: list[dict] = []
    capture_time = None
    previous_mode = controller.mode
    mode_switches = 0

    for _ in range(int(duration_s / sim.control_dt)):
        output = controller.command(state)
        state = sim.step(output.voltage)
        if output.mode != previous_mode:
            mode_switches += 1
            previous_mode = output.mode
        if capture_time is None and output.mode == ControlMode.MPC_BALANCE:
            capture_time = state.time
        rows.append(
            {
                "time_s": state.time,
                "mode": output.mode.value,
                "phi_deg": np.rad2deg(state.phi),
                "theta_deg": np.rad2deg(state.theta),
                "true_vertical_error_deg": np.rad2deg(state.true_vertical_error),
                "phi_dot_rad_s": state.phi_dot,
                "theta_dot_rad_s": state.theta_dot,
                "voltage_v": output.voltage,
                "energy_j": controller.swing_up.energy(state),
                "mpc_solve_ms": (
                    1000.0 * output.mpc.solve_time_s if output.mpc is not None else np.nan
                ),
            }
        )
        if output.mode == ControlMode.SAFE:
            break

    final_window = [row for row in rows if row["time_s"] >= rows[-1]["time_s"] - 2.0]
    balanced = [
        abs(row["theta_deg"]) < 10.0 and abs(row["theta_dot_rad_s"]) < 4.0
        for row in final_window
    ]
    solve_times = np.array(
        [row["mpc_solve_ms"] for row in rows if np.isfinite(row["mpc_solve_ms"])]
    )
    voltage = np.array([row["voltage_v"] for row in rows])
    theta = np.array([row["theta_deg"] for row in final_window])
    max_arm = max(abs(row["phi_deg"]) for row in rows)
    final_occupancy = float(np.mean(balanced)) if balanced else 0.0
    success = bool(
        controller.mode == ControlMode.MPC_BALANCE
        and capture_time is not None
        and final_occupancy >= 0.90
        and max_arm < controller.config.hard_arm_limit_deg
    )
    summary = {
        "success": success,
        "initial_angle_deg": initial_angle_deg,
        "initial_pole_rate_rad_s": initial_pole_rate,
        "initial_arm_deg": initial_arm_deg,
        "initial_arm_rate_rad_s": initial_arm_rate,
        "dynamics_seed": dynamics_seed,
        "dynamics_factors": dynamics_factors,
        "duration_s": rows[-1]["time_s"],
        "capture_time_s": capture_time,
        "final_mode": controller.mode.value,
        "final_balance_occupancy": final_occupancy,
        "final_theta_rms_deg": float(np.sqrt(np.mean(theta**2))),
        "final_theta_p95_deg": float(np.percentile(np.abs(theta), 95)),
        "max_abs_arm_deg": max_arm,
        "voltage_rms_v": float(np.sqrt(np.mean(voltage**2))),
        "voltage_saturation_fraction": float(np.mean(np.abs(voltage) >= 8.5 - 1e-6)),
        "mode_switches": mode_switches,
        "mpc_solve_mean_ms": float(np.mean(solve_times)) if solve_times.size else None,
        "mpc_solve_p99_ms": float(np.percentile(solve_times, 99)) if solve_times.size else None,
    }
    return summary, rows


def write_outputs(summary: dict, rows: list[dict], output_dir: Path) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    (output_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    with (output_dir / "trace.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    time = np.array([row["time_s"] for row in rows])
    theta = np.array([row["theta_deg"] for row in rows])
    phi = np.array([row["phi_deg"] for row in rows])
    voltage = np.array([row["voltage_v"] for row in rows])
    energy = np.array([row["energy_j"] for row in rows])
    mode = np.array([row["mode"] == ControlMode.MPC_BALANCE.value for row in rows])

    fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
    axes[0].plot(time, theta, color="#b24630")
    axes[0].axhline(0.0, color="black", linewidth=0.7)
    axes[0].set_ylabel("pole theta [deg]")
    axes[1].plot(time, phi, color="#1e6fa8")
    axes[1].axhline(300.0, color="#b24630", linestyle="--", linewidth=0.8)
    axes[1].axhline(-300.0, color="#b24630", linestyle="--", linewidth=0.8)
    axes[1].set_ylabel("arm phi [deg]")
    axes[2].plot(time, voltage, color="#2a9385")
    axes[2].set_ylabel("voltage [V]")
    axes[3].plot(time, energy, color="#7a5a00", label="pole energy")
    axes[3].fill_between(
        time, np.min(energy), np.max(energy), where=mode, alpha=0.12,
        color="#2e74b5", label="MPC balance"
    )
    axes[3].set_ylabel("energy [J]")
    axes[3].set_xlabel("time [s]")
    axes[3].legend(loc="best")
    fig.suptitle(
        f"Energy shaping -> constrained MPC | success={summary['success']} | "
        f"capture={summary['capture_time_s']:.3f}s"
    )
    fig.tight_layout()
    fig.savefig(output_dir / "trace.png", dpi=160)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--initial-angle-deg", type=float, default=180.0)
    parser.add_argument("--duration-s", type=float, default=8.0)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "artifacts" / "hanging_trial")
    args = parser.parse_args()
    summary, rows = run_trial(args.initial_angle_deg, args.duration_s)
    write_outputs(summary, rows, args.output_dir)
    print(json.dumps(summary, indent=2))
    raise SystemExit(0 if summary["success"] else 1)


if __name__ == "__main__":
    main()
