# MuJoCo validation gates

## Gate A - Model contract

- Upright and hanging geometry are exact.
- Positive motor-voltage and encoder signs match hardware.
- The controller tick is 5 ms with five 1 ms RK4 substeps.
- True-vertical error changes correctly with board roll, pitch, and arm azimuth.
- Voltage saturation is enforced in the plant wrapper.

## Gate B - Plant identification

- Replay free-swing logs and compare period, decay, and Coulomb-friction behavior.
- Replay arm voltage steps and compare acceleration, terminal speed, deadband, and direction symmetry.
- Add measured sensor filtering, one-tick latency, actuator slew, and optional motor lag.
- Freeze nominal parameters only after residual plots and numerical metrics are recorded.

## Gate C - Stationary-board swing-up

- Verify that the energy estimate increases under correctly phased pumping.
- Test both initial pumping directions and randomized initial angles/rates.
- Report swing-up time, peak voltage, arm travel, energy error, and cable-margin usage.
- Reject any controller that succeeds by consuming unsafe arm travel.

## Gate D - Capture and balance

- Define capture using angle, pole rate, arm position, and arm rate.
- Validate capture on a dense state grid, not a few hand-selected releases.
- Enforce voltage, slew, preferred arm envelope, and hard cable guard.
- Inject optimization failure and prove deterministic fallback behavior.

## Gate E - IMU-only moving board

- Validate static roll/pitch corners before dynamic motion.
- Progress through single-axis ramps, sinusoids, and two-axis smooth random motion.
- Give the controller only IMU roll, pitch, and gyro signals—never future board commands.
- Add IMU sample-and-hold, bias, noise, latency, and stale-data faults.

## Gate F - Robustness and comparison

- Randomize motor gain, inertia, damping, Coulomb friction, deadband, delay, and IMU errors.
- Use paired seeds, start states, board traces, and voltage/slew limits for every controller.
- Report success, true-vertical RMS/p95/max, arm travel, cable events, voltage effort,
  saturation, switching, solve-time percentiles, and deadline misses.
