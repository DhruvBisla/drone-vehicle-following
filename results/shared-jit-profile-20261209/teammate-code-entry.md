# Numerical code entry for the course team

The completed formulation is **13-state inner-loop prediction plus set-based camera objectives**. The predictor is the common dynamics layer; the objective lets the optimized control trajectory choose a viewpoint in a following region. There is no separate position planner. Parameters remain illustrative, with predictor-to-MuJoCo evidence rather than hardware identification.

## Read these files first

| Purpose | Entry | Status |
|---|---|---|
| Exact continuous inner loop and five-substep RK4 | [inner_loop_model.py](../../src/drone_following/inner_loop_model.py) | Frozen model used in completed studies |
| Actual rigid-body plant, feedback and hard actuators | [mujoco_plant.py](../../src/drone_following/mujoco_plant.py), [tracking_quadrotor.xml](../../models/tracking_quadrotor.xml) | Frozen MuJoCo baseline |
| Camera, costs, physical/soft constraints and acceptance | [tracking_mpc.py](../../src/drone_following/tracking_mpc.py), [framing.py](../../src/drone_following/framing.py) | Shared implementation; older defaults deliberately retained |
| Set-compatible velocity regularizer | [relative_velocity_mpc.py](../../src/drone_following/relative_velocity_mpc.py) | Opt-in objective substitution used by the new set studies |
| 200 ms input schedule composition | [relative_velocity_schedule_mpc.py](../../src/drone_following/relative_velocity_schedule_mpc.py), [schedule_mpc.py](../../src/drone_following/schedule_mpc.py) | Frozen q2 equality-block formulation |
| Zero-delay three-objective study and effective config factory | [run_set_objective_study.py](../../scripts/run_set_objective_study.py) | Six completed records |
| Set objectives with aligned/blocked execution | [run_set_delay.py](../../scripts/run_set_delay.py) | Four completed records |
| Formulation prose | [set-objective-study.md](../../docs/set-objective-study.md), [set-delay-study.md](../../docs/set-delay-study.md) | Mathematics, timestamps, soft/hard distinctions |

Use each study's `controller_for` factory with mode `region` or `region_area`; do not assume the older generic factory/default enables the new velocity expression. `fixed` in the zero-delay study is a newly matched comparator, not the old fixed-shot controller.

## Dynamics and state convention

State order is `[p_world(3), v_world(3), yaw, roll, pitch, omega_body(3), yaw_reference]`; command is `[a_world_command(3), yaw_reference_rate]`. Body angular velocity and persistent yaw reference are actual feedback states, not reset to a perfect desired attitude at each solve.

The model uses rigid-body translation, body-frame Euler dynamics and ZYX Euler-angle kinematics. Desired force is `m*(a_command + g*e3)`. Desired rotation follows force and the persistent yaw reference. The PD attitude inner loop includes gyroscopic compensation and yaw-rate feedforward at held force. Thrust is projected onto the actual body z-axis and clipped. Predictor torque uses the frozen bounded smoothing epsilon 0.001 Nm (pointwise error at most 0.0005 Nm); the MuJoCo plant retains hard torque clipping. Five RK4 substeps advance each 100 ms prediction stage. MuJoCo advances at 2 ms with its own integrator.

Frozen physical constants include mass 1 kg, principal inertias (0.02,0.02,0.04) kg m², gravity 9.81 m/s², thrust 0–25 N and torque limits (0.8,0.8,0.3) Nm. These are project baseline parameters, not claimed measured hardware properties.

## Set objective and common motion term

Let `c` be car body center, `R` car yaw rotation, `r = R.T*(p_d-c)` and `J*[x,y,z] = [-y,x,0]`. The common velocity error is

```
e_v = v_d - v_car_forecast - omega_car_forecast * J*(p_d-c)
```

Its isotropic penalty equals car-frame relative-rate regularization. It vanishes at any rotating relative equilibrium, reduces to velocity matching at zero turn rate and has no fixed-offset attraction. State, center, forecast velocity and rate share the same stage timestamp, including terminal.

Both region variants use six nonnegative preferred-face slacks. The minimum preferred-position penalty is zero inside `[-15,-4,5]` to `[-6,4,10]` m in the car frame. `region_area` adds the existing squared relative ellipsoid image-area error at weight 1; `region` uses weight 0. Centering, image motion, motion/effort/slew regularization and physical/soft bounds are otherwise shared. Camera and control objectives may still prefer some positions inside the region. The model does not guarantee area improvement in the realized closed loop: the weave area regression is retained.

The physical predicted bounds include altitude, speed, roll/pitch, force magnitude/cone, center depth and command limits. Whole-box image/depth/separation conditions and the outer following box are soft through penalties; preferred membership is also soft. Outer box is `[-25,-12,3]` to `[-3,12,15]` m. Do not label these geometric conditions hard safety invariants.

Camera/body-center height is 0.75 m above the car ground-origin message. Fixed camera tilt is 25°, FOV 70°×45°. Area is a local-pinhole-Jacobian ellipsoid surrogate, not an exact silhouette. Guarded optimization reference is 0.017229992083657594; physical evaluation reference is 0.017493216599137724. Both use the same body center; guarding changes the numeric reference.

## Configuration and evidence

[framing_inner_loop_smooth_torque.json](../../configs/framing_inner_loop_smooth_torque.json) is the shared baseline. **Effective study settings also include runner overrides and per-row config in each frozen protocol.** In particular, retained baseline communication fields do not describe the set studies: the injected causal CTRV channel uses immediate publication each 100 ms, no loss and no communication delay. Its initial turn-rate estimate is zero, then computed only from received heading/timestamp history. No future true route is available to the controller.

- [Six-case protocol/results](../set-objective-20261209/README.md): fixed/region/region+area × the two existing varying-maneuver routes, 18 s each, zero prescribed compute latency. Common velocity regularizer in all three. Six full completions and fresh 2 ms audit; 353 tests at that stage.
- [Four-case aligned execution results](../set-delay-20261209/README.md): region/region+area × the same routes, prescribed 200 ms wait and update period, q2 input equalities. Four full completions, 65,032 independent checks, all checked actual hard-state margins positive; 367 tests at that stage.
- [Current walltime diagnosis](../runtime-profile-20261209/README.md): exact Hessian/Jacobian evaluation dominates measured serial solve work. Prescribed 200 ms delay was not based on actual desktop walltime and is not a real-time guarantee.

Use common framing/region/actual-bound metrics to compare the set objectives; fixed-point RMSE is not their task score. Keep finite-sample checks distinct from continuous safety, recursive feasibility and hardware claims.

## Runtime work remains separate

The shared-MX derivative candidate changes evaluation/compilation structure only. Actual candidate gradient, Jacobian and exact Lagrangian Hessian are compiled External callbacks; f/g remain the original expanded expressions. The original mathematical problem, integration, horizon, weights, limits and acceptance gate are retained. A CasADi API binding correction (`hess_lag` option versus `nlp_hess_l` function name), clock-monitor correction and source-size administrative exception are recorded explicitly.

At this handoff draft, region compilation and eight actual-backend derivative checks pass; area compilation and frozen-problem benchmarks are pending. No runtime default has been switched, and no JIT closed-loop validation is claimed. Final status belongs to this archive's eventual README/validation. Large generated C and native `.dylib` artifacts are local build evidence, not portable source. Keep them distinct from the source/config/test entry points when preparing the later unified push.

No commit, push, public deployment, paper/site/viewer edit or course submission is performed by this numerical work.
