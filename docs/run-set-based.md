# Run the completed set-based tracker

This entry runs the existing 13-state predictor and rigid-body MuJoCo plant with the preferred-region or preferred-region-plus-area objective. It does not require historical experiment archives or a compiled derivative library. The original, unaccelerated exact-derivative implementation is the default.

The setup script requires `uv` on PATH, selects Python 3.12 and runs `uv sync --locked` from this checkout. After `sh setup.sh`, run from the repository:

```sh
.venv/bin/python scripts/run_set_based.py --objective region_area --route speed_weave --delay-ms 200
```

The default duration is 18 seconds. A new unique directory is created under `outputs/set-based/`, with effective configuration, source hashes, solver decisions, communication history, state/control/prediction arrays and metrics. The command returns nonzero if the simulation stops early; that result remains saved. Existing output directories and nesting inside an existing experiment are rejected. Explicit relative `--output` paths resolve from the repository, independent of the shell's current directory.

Use `--objective region` to remove the area term, `--route smooth_lane_change` for the other tested route, or `--delay-ms 0` for 100 ms updates without prescribed computation waiting. The 200 ms option includes application-time alignment, committed old-input prediction, physical-time warm shifting and q2 input equalities. It is a prescribed-delay simulation, not real-time execution. `--duration 0.6` is for software smoke checks; it is not the full research study. `--prepare-only` writes configuration/provenance without solving.

## Configuration and source entry

[set_based_tracking.json](../configs/set_based_tracking.json) states the effective ideal current-state channel explicitly: publish every 100 ms, no communication delay or loss. The runner injects causal CTRV forecasts using received heading history, starting with zero turn rate. It does not read future route truth for prediction. Nominal rear initialization uses only the route's initial current car state and is not a perfect turning equilibrium. Editing the communication fields away from this supported ideal channel raises an error rather than silently ignoring the change.

- [inner_loop_model.py](../src/drone_following/inner_loop_model.py): state `[p(3),v(3),yaw,roll,pitch,body omega(3),persistent yaw reference]`, command `[world acceleration(3),yaw-reference rate]`, five RK4 substeps per 100 ms.
- [mujoco_plant.py](../src/drone_following/mujoco_plant.py) and [tracking_quadrotor.xml](../models/tracking_quadrotor.xml): separate 2 ms physical plant and hard actuators. Physical constants remain illustrative baseline values, not identified hardware parameters.
- [tracking_mpc.py](../src/drone_following/tracking_mpc.py) and [framing.py](../src/drone_following/framing.py): camera, shared objectives, physical bounds, soft geometric terms and acceptance checks.
- [relative_velocity_mpc.py](../src/drone_following/relative_velocity_mpc.py): `e_v = v_drone-v_car-omega_car*J*(p_drone-car_center)`. This regularizes car-frame relative motion without a fixed-offset attraction inside the preferred region.
- [relative_velocity_schedule_mpc.py](../src/drone_following/relative_velocity_schedule_mpc.py): composition with the q2 input schedule for 200 ms execution.

`region` and `region_area` share the model, initialization, velocity regularizer, weights and bounds; only the area objective weight is 0 versus 1. Preferred membership and the outer region are soft. Whole-car FOV, physical area error, selected relative viewpoint and actual bounds are separate evaluation metrics. The area term does not guarantee better realized area error on every route.

The configuration contains controller/camera/region settings. Frozen physical constants and a few fixed implementation bounds are defined in the model/controller source, not falsely exposed as unused configuration fields. The runner rejects inconsistent controller/evaluation camera settings. Source hashes include the model XML, lazy-loaded numerical modules and dependency declarations.

See [set objective mathematics](set-objective-study.md) and [execution protocol](set-delay-study.md) for the exact costs, constraints and timestamps. The completed studies provide finite simulation evidence, not a safety, recursive-feasibility, hardware or real-time guarantee. A standalone run saves the same diagnostic arrays; dense 2 ms validation is a separate audit, not implied by successful completion alone.

## Experimental runtime backend

The shared-MX compiled-derivative work is separate. Its candidate uses compiled exact gradient/Jacobian/Lagrangian-Hessian callbacks while retaining the original expanded f/g. It is not silently enabled by this command, and a missing library never triggers a large compilation. Cache building, exactness checks, frozen-problem timings and any subsequent closed-loop validation must be reported before promoting that backend. Native generated libraries are platform-specific build artifacts.

The exact optional backend and explicit build/binding steps are documented in [compiled-backend.md](compiled-backend.md). The four full-loop regressions are complete; the default remains unaccelerated and archive-free.
