# Choosing a camera viewpoint inside a following region

This six-case study tests an objective-layer question using the already validated 13-state inner-loop predictor: can a preferred region and camera area objective choose a useful viewpoint through the optimized control trajectory? It does not introduce a separate position planner. Earlier fixed-shot CTRV/delay results motivate the shared forecast and execution machinery, but are not set-objective performance evidence.

## Matched formulation

Let c be the predicted car body center (ground-origin message plus 0.75 m), R its planar yaw rotation, and r=R^T(p−c). With J[x,y,z]=[−y,x,0],

    r_dot = R^T(v−v_car) − omega J r
    e_v = R r_dot = v−v_car−omega J(p−c).

All three controllers penalize ||e_v/3 m/s||² with weight 1. This isotropic world norm equals the car-frame relative-rate norm. It is zero at any rotating relative equilibrium, not only at a nominal offset. With omega=0 it reduces to velocity matching. It depends on predicted drone position, but has no fixed-point attraction and does not select a unique position by itself. Camera, region, control-effort and input-change costs jointly determine the selected trajectory.

Predicted position, center, velocity and omega use the same stage timestamp, including the terminal stage. The causal CTRV packet is generated only from immediately received current/previous observations; the first rate estimate is zero. Wrapped adjacent forecast headings recover the packet's constant rate, with one-sided endpoint differences. No true future curvature or route derivative reaches the controller.

| Component | Fixed comparator | Preferred region | Preferred region + area |
|---|---|---|---|
| Position | 4 × squared nominal rear error scaled (2,2,1) m | 4 × six preferred-face slacks squared, scales (2,2,1,2,2,1) m | Same region cost |
| Image area | 0 | 0 | Squared relative guarded ellipsoid area error, weight 1 |
| Velocity, image center, image motion, effort, slew | Identical | Identical | Identical |
| Physical bounds, box visibility/depth/separation soft constraints, soft outer region | Identical | Identical | Identical |

Terminal factor 3 multiplies position/region, velocity, center and area. Shared weights are center 4, image motion 0.2, acceleration 0.3, yaw rate 0.2, input change 0.6. Common slack and outer slack use weight 1000 on L1+L2. No yaw-equals-car cost is added. Nonnegative preferred slacks make their inequalities feasible at any physical position, so they do not shrink the projected physical feasible set; this does not imply easier numerical optimization. Soft geometry is not a safety guarantee.

The fixed comparator is newly run with the same relative-velocity cost. It is not identical to the archived fixed-shot controller. For region modes the objective has no dependence on fixed-position or old fixed-offset velocity reference parameters. Inside the preferred box the minimum preferred-position cost is zero; image/control costs may still vary with position.

Area uses the car body center, integrated drone attitude and local pinhole-Jacobian ellipsoid projection. Its guarded objective and guarded nominal reference share the same depth convention. Evaluation uses the unguarded physical local-Jacobian area and a common nominal rear reference. Neither is an exact silhouette. Region [-15,-4,5] to [-6,4,10] m; soft outer [-25,-12,3] to [-3,12,15] m.

## Frozen experiment

Two previously used varying-speed/curvature routes, smooth_lane_change and speed_weave, each with the three objectives. All start from the same nominal rear pose per route: r=(-12,0,12 tan25°) m, translational velocity equal to the current car velocity, level yaw looking along the car heading, zero body angular velocity, persistent yaw reference equal to initial yaw, and initial held hover input. This is nominal initialization, not a perfect turning equilibrium.

Same 18 s duration, 100 ms update, N=20, no prescribed computation delay, ideal current communication (publish every step, no delay/loss), causal CTRV, accurate 13-state predictor, 0.001 Nm predictor-only smoothing, true MuJoCo hard torque clipping, physical parameters/bounds, acceptance gate and one cold retry. No outcome-driven tuning. Existing defaults and archives remain unchanged. This adapts the supplied basic plan's set/area principle, not its full 7-state/noisy-CV/hard-outer implementation or weights/camera settings.

Preflight includes rotating equilibrium, zero-rate limit, heading wrap/endpoints, fixed X/U independent objective difference and derivatives, no old refp/refv dependence for region modes, complete NumPy objective decomposition, disabled-path array regression, and short active closed-loop checks. Protocol and source hashes are frozen before formal runs.

## Evidence and finish boundary

Primary metrics: completion; actual 2 ms state/input margins; whole-car FOV; image-center and common area error; distance to preferred region; soft outer excursions; actual relative trajectories/selected viewpoint; input changes; walltime. Do not rank set objectives by fixed-point RMSE. Windows are full, startup 0≤t<4, and continuation 4≤t≤18 s; continuation is not called steady state. If partial, comparisons use the common physical prefix; full observed coverage remains separately reported.

Fresh MuJoCo reintegration independently checks saved states and dense actual bounds. All accepted predicted constraints, causal packet/timestamp boundaries, logged relative velocity residuals and full objective components are independently recomputed. Figures use common car-frame axes with preferred/outer boxes and nominal point, plus center/area and command changes. Plot layout is descriptive, not a new selection criterion.

After the six runs and audit, review before at most two final-candidate 200 ms aligned/blocked runs. No automatic matrix expansion, solver patches, weight tuning or default replacement. Finite simulation success is not hardware sim-to-real closure, real-time execution, continuous safety or recursive feasibility.
