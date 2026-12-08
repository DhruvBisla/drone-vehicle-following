# Architecture and modeling boundaries

## Shared conventions

Use one local, ground-fixed, right-handed world frame: x and y horizontal, z up, SI units, yaw positive counterclockwise about +z. The origin can be the car's initial ground reference point. This is a simulation convention, not a global geodetic or DJI-specific convention.

The car body frame has x forward, y left and z up. A following offset such as `[-d, 0, h]` is defined in that frame and rotated by car heading before adding the car's world position. Camera coordinates are x right, y down and z forward. MuJoCo cameras view along local -z, so the mount transform must account for this convention difference.

## Information contract

At each controller update, an ideal V2V interface provides a snapshot of car position, velocity, heading and source timestamp. Baseline assumptions: exact state, zero delay, no packet loss, synchronized clock and consistent frames. The drone's current state is also known exactly. These are modeling choices, not inherent V2V guarantees.

The baseline predictor receives only the current-state message. Future simulated ground truth belongs to the scenario generator and evaluator, not to the baseline controller. `communication.py` adds an immutable finite trajectory packet, periodic publication, fixed delay and seeded loss. Its shared CTRV trajectory is a causal model prediction from current velocity and past/current heading, not a communicated route plan. Any perfect future preview is separately labeled an oracle benchmark.

## Model versus simulator

The first mathematical plant is a translation double integrator plus yaw integrator. Camera mounting is fixed to a yaw-only body at a declared downward angle; omitted roll/pitch is an approximation. Commands are net world acceleration, including the effect of ideal gravity compensation, and yaw rate.

MuJoCo provides rigid-body integration and rendering. The initial `drone_car.xml` scene remains a setup demonstration. The separate `tracking_quadrotor.xml` / `MuJoCoPlant` now integrates a free body with mass/inertia, collective thrust along its actual body z, saturated body torques, and a PD attitude loop. Horizontal acceleration requires actual body tilt. Its parameters are illustrative; individual rotors, drag, wind and hardware calibration are omitted. Merely replaying a recorded trajectory is visualization, separate from the force-driven closed loop.

## Optimization boundary

CasADi is selected because the proposed camera projection and yaw-dependent geometry can make the problem nonlinear. IPOPT is a local nonlinear optimizer; installing it does not guarantee feasibility, global optimality or real-time performance. A QP tracking baseline can be considered before adding nonlinear image terms.

The current implementation adapts the team’s original CasADi formulation in `team_mpc.py`. `controller.py` checks solver success, finite values and constraint residuals before accepting an action. `run_comparison.py` stops a run on failure and preserves diagnostics; it does not apply the debug iterate. The original weights are retained for comparability. See `docs/preliminary-results.md`.

The implemented controller optimizes scalar 3D standoff, normalized image centering, car-heading alignment and relative velocity, with input-effort penalties. The checked wrapper currently supports rectangular/pyramid FoV only; cone mode is deliberately rejected because its slack has different units and requires separate evaluation metrics. It has hard acceleration/yaw-rate/altitude constraints and soft distance/FoV/depth constraints. It does not yet implement a fixed car-frame offset cost, image-size cost, velocity hard bound or acceleration-change penalty. The MuJoCo setup camera and team-controller camera use different illustrative configurations; they are not silently mixed.

That paragraph describes the preserved team baseline. The new `TrackingMPCController` instead predicts nine states, including roll/pitch lag, uses a full-attitude camera transform, follows a compatible behind/above reference, and penalizes normalized position/velocity/image/image-motion/input-change errors. It includes a desired-tilt cone and speed bound. `camera_tracking_no_attitude` keeps the new cost and limits but restores double-integrator/yaw-only prediction as an ablation. See [the model, scales, weights and literature](literature-and-controller-design.md). Both candidates still constrain only a target point; the evaluator additionally reports car-box visibility, without claiming occlusion or perception validation.

## Decisions still to make

- Following geometry and its consistency with desired image size and heading.
- Camera intrinsics, mounting angle, car extent and field-of-view handling.
- Cost normalization/weights, horizon and sampling time.
- Hard versus soft constraints, terminal ingredients and solver-failure behavior.
- Car maneuver bounds and what theory can be supported under those assumptions.
- Whether a detailed MuJoCo plant is worth the implementation effort before the course deadline.

## Official references

- [MuJoCo overview](https://mujoco.readthedocs.io/en/stable/overview.html): what the physics engine and renderer provide.
- [MuJoCo Python interface](https://mujoco.readthedocs.io/en/stable/python.html): installation, stepping and macOS viewer requirements.
- [CasADi documentation](https://web.casadi.org/docs/): symbolic modeling and nonlinear optimization interfaces.

These are implementation references, not a completed related-work review.
