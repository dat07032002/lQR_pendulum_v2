# Furuta Classical Control

Independent classical-control project for the two-axis moving-board Furuta pendulum.

The successful RL project is a read-only benchmark. Its LQR gains, observer, and balance
implementation are intentionally not imported here.

## Validation strategy

MuJoCo is the nonlinear plant used to validate each design stage:

1. Coordinate, sign, timing, and true-vertical geometry checks.
2. Open-loop and system-identification replay checks.
3. Energy-shaping swing-up on a stationary board.
4. Capture and balance on a stationary board.
5. IMU-only disturbance rejection under roll/pitch motion.
6. Parameter, friction, noise, delay, and voltage-limit robustness.
7. Matched comparison against PID and the frozen RL benchmark.

No controller is accepted from plots alone. Every stage must emit machine-readable metrics and
pass deterministic tests before hardware work.

## Quick start

```powershell
cd C:\Users\thanh\Desktop\furuta_classical_control
python scripts\validate_model.py
python -m unittest discover -s tests -v
python scripts\run_swingup_balance.py
python scripts\evaluate_initial_states.py
python scripts\evaluate_randomized.py --episodes 20
python scripts\evaluate_moving_board_lqr.py
python scripts\view_moving_board_lqr.py --profile sine-two-axis
```

## Initial simulation contract

- MuJoCo physics step: 1 ms, RK4.
- Controller step: 5 ms (200 Hz).
- Coordinates: `phi` is arm angle; `theta=0` is upright in the Python API.
- XML pole joint coordinate: `q_pole = theta + pi`.
- Input: motor voltage, converted to torque by `Km = 0.0127 N m/V`.
- Board sensing: roll, pitch, roll rate, and pitch rate only.
- True-up is calculated geometrically from the pole pivot and tip positions in world coordinates.
- Default validation voltage limit: 8.5 V; change only through explicit configuration.

## Project layout

```text
models/furuta_board.xml      independent nonlinear MuJoCo plant
src/furuta_control/sim.py   simulation wrapper and state/geometry contract
scripts/validate_model.py   deterministic open-loop validation report
tests/test_sim_contract.py  regression tests for signs, timing, and geometry
```

The moving-board design uses energy shaping for swing-up and a newly derived LQI regulator
(LQR with an arm-position integral state) for balance. The regulator is derived from a fresh
finite-difference linearization of this project's MuJoCo model; no gains or observer code are
imported from another repository. Board commands are hidden from the controller. It receives only
measured board roll and pitch, computes the gravity-aligned reachable equilibrium, and regulates
the pendulum around it. The arm reference is rate-limited and confined to +/-120 degrees to avoid
cable winding. Generated plots, traces, and summaries are written under `artifacts/`.

The older MPC result remains available as a comparison. Run the moving-board LQR evaluation for
the current results. All five nominal profiles pass with the existing characterized sensor and
actuator pipeline; see `RESULTS_MOVING_BOARD_LQR.md`. The combined randomized robustness gate is
not yet passing, so this is not yet a hardware-release controller.
