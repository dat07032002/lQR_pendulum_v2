# Stationary-board swing-up and balance result

Date: 2026-08-05

## Result

The nominal MuJoCo pendulum swings from exact hanging to the capture region and remains balanced
under the constrained MPC controller.

Exact-hanging 8 s trial:

- Success: yes
- Capture time: 0.300 s
- Final 2 s balance occupancy: 100%
- Final pole-angle RMS: 1.61 deg
- Final pole-angle p95: 2.08 deg
- Maximum absolute arm travel: 256.42 deg
- Voltage RMS: 1.00 V
- Voltage saturation fraction: 0.5%
- Mode switches: one (energy shaping to MPC)
- MPC solve mean: 3.82 ms
- MPC solve p99: 5.20 ms

Initial-angle grid:

- 12/12 successful from +/-45, +/-60, +/-90, +/-120, +/-150, and +/-180 deg.
- Worst final pole-angle RMS: 1.67 deg.
- Worst maximum arm travel: 256.42 deg.

Independent randomized validation:

- 20/20 successful with randomized initial angle, pole rate, arm angle/rate, motor gain,
  arm/pole damping, and arm/pole Coulomb friction.
- Worst final pole-angle RMS: 1.98 deg.
- Worst maximum arm travel: 269.46 deg.
- Worst MPC solve p99: 4.60 ms in the standalone randomized run.

## Controller used

- Swing-up: pole-energy shaping with symmetric initial kick, arm position/rate terms, voltage
  saturation, and a conservative initial-angle gain schedule.
- Balance: a new 30-step condensed linear MPC identified directly from the independent MuJoCo
  plant around upright.
- MPC constraints: +/-8.5 V and +/-2.0 V per predicted 5 ms step.
- MPC is solved every two simulation ticks (100 Hz) while sensing and command application remain
  at 200 Hz.
- Supervisor: full-state capture condition, two-step confirmation, 45 deg exit hysteresis,
  solver-failure stop, and a 300 deg hard arm guard.

No gains, observer, matrices, or controller code from the unreliable repository LQR are used.

## Important limitations

This is a simulation result, not a hardware claim. Board roll/pitch motion, IMU noise/latency,
encoder filtering, motor deadband/lag, and hardware current/thermal behavior are not yet part of
this successful test.

Arm travel is the main concern. The randomized maximum of 269.46 deg leaves only 30.54 deg before
the current 300 deg simulation guard. Before hardware deployment, swing-up must be redesigned or
optimized for a larger cable margin, and the guard must match the actual rig.

The next validation gate is IMU-only moving-board balance: static tilt corners first, then slow
single-axis ramps, then two-axis motion. Hardware deployment should not begin before that gate and
the latency/noise robustness gate pass.
