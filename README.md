# Camera-aware drone following

A nonlinear MPC controller follows a moving car with a rigid-camera drone.
The controller predicts 13 states, including attitude, body angular velocity,
and yaw-reference memory. A separate MuJoCo plant applies collective thrust
and body torques. The car follows a prescribed lane-change trajectory; its
forecast uses only current and previous state observations.

## Run

Install [uv](https://docs.astral.sh/uv/), then run from this directory:

```sh
uv sync --locked
uv run python scripts/run.py --output outputs/lane-change
uv run python scripts/plot.py outputs/lane-change
uv run python scripts/replay.py outputs/lane-change
```

On macOS, launch native replay with `uv run mjpython scripts/replay.py outputs/lane-change`.
Replay displays recorded actual poses and a camera inset with the configured
FOV aspect. The main viewport follows the drone/car pair; `--camera drone`
selects the onboard viewpoint. Visibility metrics come from the geometric
projection, independent of native window dimensions.

Use `--duration 0.3` for a short run. An output directory must be new; failed
runs retain partial trajectories and solver diagnostics. Simulation returns
a nonzero exit code if the controller cannot produce an accepted solution.

## Controller

`configs/default.json` contains the sample interval, horizon, camera, following
regions, bounds, and weights. All seven terms are summed at each stage:

| Residual | Weight |
|---|---:|
| Six preferred-region face slacks, scaled by 1 m | 5 |
| Six outer-region face slacks, scaled by 1 m | 1000 |
| Physical image center, normalized by FOV half-extents | 4 |
| Physical ellipsoid image area / reference area minus 1 | 1 |
| Velocity relative to the rotating car frame, scaled by 3 m/s | 1 |
| Command divided by bounds (6, 6, 6, 2) | 0.05 |
| Command change divided by the same bounds | 0.2 |

Each term is a weighted sum of squared residual components. The final stage
has ordinary weight. Region penalties are zero inside their respective boxes;
the nominal rear pose is used only for initialization and reference image area.
The velocity residual includes car-frame rotation, allowing any steady relative
position. The first input change is measured from the actual previous command.

The physical-depth camera formula uses an auxiliary depth variable constrained
equal to geometric depth and bounded below by 1 m. IPOPT extracts this simple
bound and uses zero bound relaxation, keeping trial denominators positive.
The projection and ellipsoid Jacobian both use this physical depth.

The predictor uses five RK4 substeps per 100 ms stage; MuJoCo integrates at 2 ms.
Shared physical parameters are in `parameters.py`. Predictor torque saturation
uses a 0.001 N·m smooth approximation; the plant uses hard clipping.
Full-state feedback includes body rates and persistent yaw-reference memory.
IPOPT solutions require success, finite values, and constraint residual at most
1e-4. A failed solve receives at most one cold retry, preserving physical state
and the previous applied input.

## Outputs and checks

Each run writes `config.json`, `summary.json`, `decisions.json`, and
`trajectory.npz` under the specified output directory. State arrays contain the
initial sample and every executed step. Predictions, inputs, and optimized
slacks contain one record per accepted command. A failed forecast is saved
separately. Drone-state order is position (3), velocity (3), yaw, roll, pitch,
body angular velocity (3), yaw reference. Region-face order is +x,+y,+z,-x,-y,-z.

Metrics distinguish actual geometric excursions from optimized slacks.
Invalid projection samples retain validity flags and make aggregate image
errors unavailable, rather than silently disappearing from averages. Actual
altitude, speed, tilt, and center-depth margins are checked every 2 ms;
image/visibility and following metrics are sampled every 100 ms.

```sh
uv run pytest -q
uv run python scripts/replay.py outputs/lane-change --validate-only
```

This is an offline simulation with illustrative physics and exact state
information. Both following regions are soft. Whole-car visibility and
separation are measured, not constrained. The ellipsoid projection is a local
area approximation. There are no rotor dynamics, wind, drag, perception,
hardware validation, or real-time guarantees.
