# Saved-state demo handoff

Each path is `<route>/<mode>/`, with routes `smooth_lane_change`, `speed_weave` and modes `current_cv`, `causal_ctrv`. Load `summary.json`, `trajectory.npz`, `decisions.json` and `communication.json` together. Both routes have complete 18 s coverage here; future consumers should derive lengths from arrays and respect `completed`/`evaluated_duration_s`, not pad partial records.

| NPZ field | Shape in these runs | Meaning |
|---|---|---|
| `drone`, `car` | 181 × 7 | Actual world p xyz, world v xyz, yaw; t = index × 0.1 s |
| `quaternion_wxyz` | 181 × 4 | Actual drone orientation; use for the rigid body/camera |
| `euler_rpy_rad` | 181 × 3 | Actual roll, pitch, yaw |
| `angular_velocity_body_rad_s` | 181 × 3 | Actual body angular velocity |
| `yaw_reference_rad` | 181 | Persistent yaw reference; not actual yaw |
| `inputs` | 180 × 4 | Actually held acceleration xyz and yaw-rate commands on [k dt,(k+1)dt) |
| `pattern_beta_requested_rad`, `pattern_beta_actual_rad`, `pattern_bearing_error_rad` | 181 | Requested/actual car-frame viewpoint and wrapped error |
| `pattern_position_error_m` | 181 | Actual error from requested car-frame offset |
| `pattern_reference_position_world` | 181 × 3 | Requested pose evaluated at actual car state; display reference, not executed drone path |
| `car_corner_uv`, `car_corner_depth` | 181 × 8 × 2; 181 × 8 | Actual rigid-camera projection of all eight corners |
| `framing_ellipsoid_area` | 181 | Image-area proxy; not rendered silhouette |
| `command_origin_decision` | 180 | Which decision supplied the held command; first two entries −1 mean initial hover |
| `solve_steps`, `apply_steps`, `plan_origin_steps` | 89 each | Submit 0,2,…176; apply/plan origin 2,4,…178 |
| `car_predictions`, `drone_predictions`, `control_predictions` | 89 × 21 × 7; 89 × 13 × 21; 89 × 4 × 20 | Accepted plans indexed by decision, not by physical frame |
| `future_car_truth` | 89 × 21 × 7 | Evaluation-only future; never feed this to a depicted causal predictor |

`decisions.json` has 89 events. Each includes `step`, `ready_step`, `applied_step`, `plan_origin_step`, actual submission feedback, `held_input`, frozen car forecast (23 × 7), forecast timestamps and plan timestamps, waiting prediction (11 × 13 at 20 ms), optimization initial state, action and solver diagnostics. Waiting starts at submission and ends at ready time; the previous command remains active until then. New packets arriving during that wait are logged but do not update the submitted plan.

At a demo physical time t, the active command comes from the most recent `applied_step` ≤ floor(t/dt), not the most recent submitted decision. Highlight pending computation separately. Do not animate an optimized plan as the actual drone trajectory. Initial hover lasts 0.2 s; both modes have identical initial state and first command. Camera calibration and physical geometry come from the saved config and existing shared replay scene; do not rewrite pose/yaw to enforce an ideal look-at.

FOV comparison should use saved corners/depth and the saved camera FOV, with the common image-area reference in the summary. Keep requested-versus-actual viewpoint and 200 ms prescribed delay/update cadence visible. Rendering between 100 ms actual state samples is interpolation for playback, not extra measured or simulated evidence. `physics-audit.npz` provides independent 2 ms replay diagnostics for actual margins. A visually smooth replay is not a real-time controller claim.

The primary side-by-side contrast is CV versus CTRV with identical 200 ms execution settings. The zero-delay archive can be labeled context, but cadence/blocking differ as well, so do not caption it as an isolated delay-only comparison.
