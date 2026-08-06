# Moving-board LQR validation

## Controller

This controller is independent of the unrelated repository LQR. A 200 Hz discrete model is
obtained by finite-differencing the upright MuJoCo plant. The implemented balance controller is
LQI: ordinary discrete LQR applied to the four physical error states plus one arm-position
integral state. Its nominal gain is:

```text
K = [-5.577373, -45.897550, -1.410271, -3.175279, -1.601966]
```

The state order is arm angle error, pole angle error, arm rate error, pole rate error, and
integrated arm angle error. Voltage and per-tick voltage slew are limited to 8.5 V and 2.0 V.

The board-motion command is not supplied to the controller. Measured board roll and pitch are
rotated into the board frame to calculate a gravity-aligned equilibrium. Because the pendulum has
one hinge degree of freedom, the planner also chooses an arm azimuth that makes the hinge axis
horizontal. Equivalent azimuth branches are selected inside a cable-safe +/-120 degree reference
interval and the reference is rate-limited to 30 degrees/s. A 1.5 degree level deadband covers
the characterized combined mounting/tare uncertainty without commanding an arbitrary arm azimuth.

The validation plant now reuses the existing characterized I/O model: 5 ms controller period,
one action-delay step, alpha=0.5 encoder-rate filters, 100 Hz BNO086 orientation reports,
3.7 ms gyro-path latency plus 2--3 ms orientation latency, 0.012 degree orientation noise,
the existing mounting/tare-error bounds, and a 6 ms nominal actuator lag (the midpoint of the
existing 3--9 ms robustness range). No new identification data were invented for this controller.

## Nominal MuJoCo result

Every case starts exactly hanging, swings up using energy shaping, captures LQR at 0.275 s, and
then begins board motion at 1.0 s. Metrics cover the final two seconds of a 12 s run.

| Board profile | Success | Vertical RMS | Vertical p95 | Under 10 deg | Max arm |
|---|---:|---:|---:|---:|---:|
| static roll +10 deg | yes | 1.59 deg | 2.04 deg | 100% | 229.8 deg |
| static pitch +10 deg | yes | 1.38 deg | 1.78 deg | 100% | 229.8 deg |
| static roll +10 / pitch -10 deg | yes | 1.74 deg | 2.37 deg | 100% | 229.8 deg |
| roll sine, 8 deg at 0.15 Hz | yes | 1.51 deg | 2.87 deg | 100% | 229.8 deg |
| two-axis sine, 7/5 deg at 0.10/0.13 Hz | yes | 2.06 deg | 3.63 deg | 100% | 229.8 deg |

## Robustness status

The earlier 20/20 result used ideal instantaneous sensors and therefore no longer qualifies the
current measured-I/O controller. The nominal characterized pipeline passes all five profiles.
A combined sensor-error/plant-randomization sweep is not yet passing reliably because swing-up
capture is sensitive to the delayed state near the edge of the LQR region of attraction. This is
an explicit controller limitation, not a request for more hardware measurements.

## Interpretation and remaining work

The result demonstrates swing-up and moving-board balance in the current nonlinear MuJoCo model.
It does not yet establish hardware readiness. The known sensor and actuator effects are now in the
simulation, but the controller still needs a more robust delayed-state capture design before a
hardware attempt. Faster and larger two-axis board motion must also be mapped as an operating
envelope rather than assumed safe.

Reproduce with:

```powershell
python scripts\evaluate_moving_board_lqr.py
```
