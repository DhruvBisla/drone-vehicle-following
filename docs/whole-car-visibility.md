# Whole-car visibility: implementation and matched MuJoCo study

December 8, 2026. This extends the existing attitude-aware controller with finite-target visibility constraints. It is a supporting experiment for the teammate's set-based/image-size plan; preferred-region tracking, ellipsoid-area cost and noisy-position estimation are **not implemented** by this change. A later [matched region/area study](framing-objectives.md) now implements the first two; its different common geometry and hard outer region are documented separately.

## What changed

The new `camera_tracking_box` controller predicts the eight corners of the same illustrative 4 × 1.8 × 1.5 m box used in the archived evaluator. For a predicted ground reference `p_c` and heading `yaw_c`, each corner is `p_c + Rz(yaw_c) [±2, ±0.9, {0,1.5}]`. Heading and position come only from the selected information predictor. The target origin remains on the ground; it is not silently replaced by the car center.

Each future corner receives the existing four optical FOV-face inequalities and the same positive-depth inequality. There are still three dimensionless slacks per stage: separation, FOV and depth. All corners share the latter two, so the slack cost is not multiplied by eight. The original reference point lies in the box's convex hull; the corner inequalities also imply its corresponding affine optical inequalities. These are soft constraints on predicted samples, not a guarantee on the actual plant between updates.

The following reference, velocity reference, point-centering and image-motion costs, weights, attitude-lag model, initial state, camera geometry, MuJoCo plant, and information modes are unchanged. `camera_tracking` remains the default point-constrained controller. The unchanged team baseline and yaw-only ablation are retained.

Implementation: [tracking_mpc.py](../src/drone_following/tracking_mpc.py), [target_geometry.py](../src/drone_following/target_geometry.py), [runner](../scripts/run_tracking_experiment.py). Frozen study configuration: [whole_car_visibility.json](../configs/whole_car_visibility.json).

## Results and tradeoffs

[Full 16-run table and CSV](../results/whole-car-20261208/README.md) · [comparison figure](../results/whole-car-20261208/comparison.png)

All 16 runs completed 180 control steps (18 s). Every visibility percentage includes all 181 state samples, including initialization. The two routes and four information modes match the preceding experiment; both routes have now been examined, so this is a development ablation rather than a new unseen-route evaluation.

| Condition | Box outside, point → corners | Standoff RMSE, point → corners |
|---|---:|---:|
| Team / current CV | 50.8% → 16.6% | 1.426 → 5.214 m |
| Team / delayed CV | 60.2% → 22.1% | 1.951 → 7.063 m |
| Team / shared CTRV | 65.2% → 13.3% | 2.200 → 4.966 m |
| Team / oracle | 19.3% → 0% | 0.545 → 2.170 m |
| Smooth lane change / current CV | 2.2% → 0% | 0.487 → 0.530 m |
| Smooth lane change / delayed CV | 2.2% → 0% | 0.498 → 0.539 m |
| Smooth lane change / shared CTRV | 2.2% → 0% | 0.492 → 0.538 m |
| Smooth lane change / oracle | 2.8% → 0% | 0.471 → 0.519 m |

All new runs have zero target-point FOV loss and zero sampled distance below 4 m. The corresponding point-constrained team-route delayed-CV and shared-CTRV runs violate the 4 m buffer in 7.7% and 5.0% of samples. This observed improvement does not certify collision avoidance: separation is measured to the ground reference and is a soft prediction constraint.

On the team route, causal corner-constrained runs still have positive FOV/depth slack and realized clipping. The optimizer trades off its fixed following objective against visibility. A complete run is not proof that all physical constraints held. On the smooth route, sampled whole-box framing improves with a small distance-error increase.

Computation becomes a practical limitation: the eight-corner runs have solve/validation p95 values of about 122–310 ms at a nominal 100 ms control interval. All three causal team-route corner runs exceed that interval on every solve in this shared-desktop run. The two route processes overlapped, so these figures are descriptive rather than isolated benchmarks. The simulation pauses while solving; it does not inject compute latency into physics. Therefore these are offline closed-loop results, not a demonstrated 10 Hz real-time controller.

The new area diagnostic is the **unclipped projected bounding rectangle divided by image area**, evaluated only when all corners have positive depth. It is not the plan's projected-ellipsoid silhouette area, an image measurement or detector confidence. It records whether improved containment accompanies changes in apparent size, but no image-size objective is optimized yet.

## How this uses the plan and papers

The plan's finite target geometry makes the center-point versus whole-object distinction explicit. Its first pass only observes FOV containment; enforcing all box corners is our additional experiment, not a literal implementation of the plan.

[Jacquet and Franchi, Eq. (5), PDF p. 3](https://ris.utwente.nl/ws/files/250005265/Jacquet_2020_Motor_and_perception_constrained_nm.pdf) gives point-feature horizontal/vertical FOV inequalities. Applying analogous inequalities to all vehicle corners extends that geometric idea; their motor-level NMPC and guarantees are not reproduced. [Falanga et al.](https://rpg.ifi.uzh.ch/docs/IROS18_Falanga.pdf) already motivates the existing attitude-dependent image-position and image-motion terms. Adding those terms again would not be a new contribution here. The current reduced attitude response remains separate from the force-driven MuJoCo plant.

The next controlled implementation should test **fixed offset → preferred region → preferred region plus area**, with the same plant/camera/initial state and the same selected visibility constraints. The region should be defined consistently relative to the car center or ground reference; the plan uses the center 0.75 m above the ground. Do not copy its wider FOV, different mount angle, longer car or higher initial condition into just one candidate.

Set-only should replace point-position attraction with distance-to-preferred-box penalties, while explicitly deciding whether to retain velocity matching. Set-plus-area should add the guarded Jacobian ellipsoid-area residual with a declared reference area. Evaluate preferred-region violation, actual separation, full-car FOV, area error, image motion, control slew, completion and compute time; fixed-offset RMSE alone would penalize legitimate movement inside a following set. Start with noiseless straight motion and displaced initialization, then these routes. Add noisy-position fitting separately from packet delay/loss.

## Reproduce and inspect

From `final_project`, choose fresh output directories:

```sh
.venv/bin/python -m pytest -q
.venv/bin/python scripts/run_tracking_experiment.py --config configs/whole_car_visibility.json --scenario team_route --output outputs/whole-car/team_route
.venv/bin/python scripts/run_tracking_experiment.py --config configs/whole_car_visibility.json --scenario smooth_lane_change --output outputs/whole-car/smooth_lane_change
.venv/bin/python scripts/summarize_visibility_study.py outputs/whole-car
.venv/bin/python tools/audit_tracking_results.py outputs/whole-car/team_route outputs/whole-car/smooth_lane_change
```

For native recorded-state replay from a desktop Terminal:

```sh
.venv/bin/mjpython scripts/view_tracking_run.py results/whole-car-20261208/team_route/camera_tracking_box--mujoco_rigid_body--current_state_cv.npz --camera follow --speed 0.5
```

This native command plays stored MuJoCo poses; it does not rerun MPC. New-run pose/data validation passed without graphics. The existing desktop viewer was previously confirmed by the user; this round does not claim a new native-rendering check. Numerical visibility uses the analytical 70° × 45° FOV, not the native viewport's aspect-dependent frustum.

## Verification record

The full suite passed **58 tests**, including independent box rotation/projection, a visible-point/clipped-car counterexample, accepted corner constraints with shared slacks, and a default-controller regression.

Both saved-data audits passed (13,522 checks per route, eight complete runs each). The [additional independent audit](../results/whole-car-20261208/box-action-reintegration.json) reintegrated all eight box runs from their applied controls through fresh MuJoCo plants: 1,440 control steps, maximum absolute discrepancy 8.88e-16. Independently composed car-yaw and drone-quaternion transforms reproduced all 16 runs' corner UV/depth values (maximum discrepancies 1.07e-14 and 4.97e-14 m). Area, margin and visibility metrics matched. All eight default point-controller state/input arrays are bitwise identical to the preceding archive. These checks establish numerical consistency and regression preservation, not physical calibration or formal guarantees.
