# Experiment plan

**Plan plus an initial executed baseline.** One 18-second team scenario has been run in both information modes; see [preliminary results](preliminary-results.md). Further scenarios and systematic validation below remain planned. Setup smoke tests are tracked separately.

The next implemented study is `scripts/run_tracking_experiment.py` with `configs/tracking_experiment.json`. It crosses controller (original team, new cost/yaw-only ablation, new attitude-aware MPC), plant (exact double integrator or MuJoCo free body), and information (ideal CV, lossy/delayed CV, shared finite CTRV, oracle). The separate analytic `smooth_lane_change` route is held out from the first controller design. Parameters/weights are fixed before evaluating it; one loss seed does not establish statistical robustness.

The causal channel uses 5 Hz publication, 0.2 s delay and 10% Bernoulli loss with seed 7, plus an explicit ideal bootstrap at t=0. The finite shared prediction spans 3 s; receiver tail extrapolation is logged if it is exhausted. Each mode's prediction quality is additionally evaluated for the full route independently of controller completion. Do not compare a failed 0.7 s run's tracking RMSE to a completed 18 s run as if they had equal coverage.

## Research questions

1. Can a constrained MPC controller balance relative-position tracking, image framing and smooth control?
2. When does communicated trajectory lookahead improve on current-state sharing with a constant-velocity predictor?
3. How does performance change under sharper maneuvers or model mismatch?

## Initial scenarios

Start with straight constant-speed motion, then acceleration/braking, a smooth turn and a lane-change-like maneuver. Use continuous trajectories with explicitly stated speed/acceleration/yaw-rate bounds. Do not make physically impossible jumps and interpret controller failure as meaningful vehicle behavior.

## Comparisons

Hold actual car trajectory, initial drone state, plant, constraints, sampling time and evaluation interval fixed when comparing information modes. Document tuning effort. A future shared plan is a prediction with a generation method and possible error; perfect future truth is a separate oracle condition. The first comparison preserves the team notebook’s cost weights and dynamics; broader comparisons and retuning remain to be done.

## Measures

- Relative-position tracking RMSE and maximum error, in meters.
- Image-center error, desired-size error and out-of-view fraction.
- Acceleration and discrete jerk, with units and sampling interval stated.
- Constraint violation magnitude and duration.
- Solver status, infeasible/failed solves, solve-time median and tail, and deadline misses.

Do not equate the weighted optimization objective with every evaluation metric. Report failures rather than omitting failed samples.

## Reproducibility record

Each research run should save a unique run identifier, configuration, scenario definition, seed if randomness is used, package versions, source revision, timestamp, controller information mode, state/input logs, predictions, constraint/solver diagnostics and metrics. Figures must be generated from saved data. Label setup runs, prescribed-trajectory visualizations, closed-loop simulations and physical measurements separately.

## Theory

Recursive feasibility is a conditional guarantee that feasibility persists after executing the first input. Stability is a separate property. Neither follows from a low tracking error in a simulation. Decide whether formal results are in scope only after the disturbance assumptions, constraints and terminal design are explicit.
