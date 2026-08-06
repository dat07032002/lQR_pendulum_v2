"""Independent randomized validation of the nominal swing-up/MPC controller."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from run_swingup_balance import run_trial  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--seed", type=int, default=20260805)
    args = parser.parse_args()
    rng = np.random.default_rng(args.seed)
    rows = []
    for episode in range(args.episodes):
        initial_angle = float(rng.uniform(-180.0, 180.0))
        if abs(initial_angle) < 25.0:
            initial_angle = float(np.sign(initial_angle or 1.0) * 25.0)
        summary, _ = run_trial(
            initial_angle,
            8.0,
            initial_pole_rate=float(rng.uniform(-1.0, 1.0)),
            initial_arm_deg=float(rng.uniform(-15.0, 15.0)),
            initial_arm_rate=float(rng.uniform(-0.5, 0.5)),
            dynamics_seed=args.seed + episode,
        )
        summary["episode"] = episode
        summary["dynamics_factors"] = json.dumps(summary["dynamics_factors"], sort_keys=True)
        rows.append(summary)

    output = ROOT / "artifacts" / "randomized"
    output.mkdir(parents=True, exist_ok=True)
    with (output / "episodes.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    result = {
        "seed": args.seed,
        "episodes": len(rows),
        "successes": sum(row["success"] for row in rows),
        "success_rate": float(np.mean([row["success"] for row in rows])),
        "worst_max_abs_arm_deg": max(row["max_abs_arm_deg"] for row in rows),
        "worst_final_theta_rms_deg": max(row["final_theta_rms_deg"] for row in rows),
        "worst_mpc_solve_p99_ms": max(
            row["mpc_solve_p99_ms"]
            for row in rows
            if row["mpc_solve_p99_ms"] is not None
        ),
        "failed_episodes": [row["episode"] for row in rows if not row["success"]],
    }
    (output / "summary.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["success_rate"] == 1.0 else 1)


if __name__ == "__main__":
    main()
