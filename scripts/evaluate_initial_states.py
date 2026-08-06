"""Evaluate swing-up and MPC balance across a deterministic initial-angle grid."""

from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))

from run_swingup_balance import run_trial  # noqa: E402


def main() -> None:
    angles = [180, 150, 120, 90, 60, 45, -45, -60, -90, -120, -150, -180]
    rows = [run_trial(float(angle), 8.0)[0] for angle in angles]
    output = ROOT / "artifacts" / "initial_state_grid"
    output.mkdir(parents=True, exist_ok=True)
    with (output / "episodes.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = {
        "episodes": len(rows),
        "successes": sum(row["success"] for row in rows),
        "success_rate": float(np.mean([row["success"] for row in rows])),
        "worst_max_abs_arm_deg": max(row["max_abs_arm_deg"] for row in rows),
        "worst_final_theta_rms_deg": max(row["final_theta_rms_deg"] for row in rows),
        "worst_mpc_solve_p99_ms": max(row["mpc_solve_p99_ms"] for row in rows),
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    raise SystemExit(0 if summary["success_rate"] == 1.0 else 1)


if __name__ == "__main__":
    main()
