# Following-region and image-area MPC

December 8, 2026. The teammate plan's preferred following region and local ellipsoid image-area objective are now implemented as separate experimental options. This is a matched objective study on the existing MuJoCo plant, not a replacement of the original baseline or a full reproduction of the plan.

## Three matched objectives

[Configuration](../configs/framing_objectives.json) · [controller](../src/drone_following/tracking_mpc.py) · [geometry](../src/drone_following/framing.py) · [physical evaluation](../src/drone_following/framing_metrics.py)

| Controller | Position contribution | Area contribution |
|---|---|---|
| `framing_fixed` | Squared error to a fixed trailing reference | None |
| `framing_region` | Squared distance to the preferred box | None |
| `framing_region_area` | Same preferred-box penalty | Relative projected-area error, weight 1 |

All three use the same dynamics, car-center image target, box-corner visibility, hard outer region, positive center-depth constraint, initial state, camera, reference velocity, image-centering/motion regularizers, input effort/slew and existing weights. The last state's position, velocity, centering and optional area terms share the terminal multiplier 3. No comparison against the old 8 m, ground-point setup should be interpreted as isolating the new objective: that is a different configuration.

The velocity reference is still the derivative of the same fixed-offset reference. It favors the turning velocity associated with that offset. Thus the region variant removes point-position attraction but retains this velocity regularizer; it is not the plan's fully free choice of position inside the set. Both choices and the unmodified weight 4 for position are deliberate adaptations to isolate the new terms.

## Coordinates and common reference

`CarState.position` remains the **ground reference**. Vehicle dimensions remain 4 × 1.8 × 1.5 m and the eight visibility corners remain at local z = 0 or 1.5 m. Only the region origin, image target and nominal following reference use the car center, 0.75 m above the ground. No box corner is shifted twice.

The plan specifies height above the car center. Its preferred box is

$$
r_{\min}=(-15,-4,5)^\top,\qquad r_{\max}=(-6,4,10)^\top\ \mathrm{m},
$$

where

$$
r=R_z(\psi_c)^\top\left(p_d-p_{c,\mathrm{ground}}-[0,0,0.75]^\top\right).
$$

The larger hard nominal box is $[-25,-12,3]^\top\leq r\leq[-3,12,15]^\top$ m, imposed on all three controllers. The minimum predicted camera-center depth is 1 m. These are nominal prediction constraints, not robust constraints against uncertain vehicle motion or downstream tracking error. The common hard box already implies predicted ground-reference separation at least $\sqrt{3^2+3.75^2}\approx4.802$ m; any observed 4 m compliance should not be attributed to the cost alone.

The old 8 m reference would lie below the preferred box. For this study, all three candidates instead share a level-camera reference 12 m behind the car center, with the existing 25° mount:

- Height above center: $12\tan25^\circ=5.595692$ m.
- World altitude over flat ground: 6.345692 m.
- Center slant distance: $12/\cos25^\circ=13.240535$ m.
- Camera FOV: unchanged at 70° horizontal × 45° vertical.

The maneuver and recovery runs keep the old initial drone state `[-9, -1.5, 4, 4, 0, 0, 0.05]`. Its center-relative height is 3.25 m, inside the outer box but below the preferred region. A separate nominal check initializes exactly at the new reference with level attitude and matching 4 m/s velocity.

## Preferred-region cost

Six nonnegative face slacks in meters satisfy

$$
r\leq r_{\max}+\epsilon^+,\qquad
-r\leq-r_{\min}+\epsilon^-,\qquad\epsilon^\pm\geq0.
$$

The position term is

$$
\ell_p=4\left\|\operatorname{diag}(2,2,1,2,2,1)^{-1}
\begin{bmatrix}\epsilon^+\\\epsilon^-\end{bmatrix}\right\|_2^2.
$$

After minimizing over the slacks, the term is zero inside the preferred box and increases quadratically outside it. The scales preserve the fixed-reference loss's axis stiffness, rather than introducing the plan's different weight/scales in the same experiment. Interior-point solves can retain tiny positive numerical slacks even at an interior optimum. These six slacks are separate from the existing distance/FOV/depth slacks and their weight 1000.

## Local projected ellipsoid area

The vehicle-centered ellipsoid has semiaxes $(2,0.9,0.75)$ m. At a predicted stage let $q=(X,Y,Z)^\top$ be its center in optical coordinates and $R_{CV}$ map vehicle axes to optical axes. Define

$$
J_\pi=\begin{bmatrix}1/Z&0&-X/Z^2\\0&1/Z&-Y/Z^2\end{bmatrix},\quad
B=J_\pi R_{CV}\operatorname{diag}(2,0.9,0.75),
$$

$$
A=\pi\sqrt{\det(BB^\top)}.
$$

This is the plan's **local pinhole-Jacobian approximation**, not an exact perspective silhouette or bounding rectangle. The implementation computes the determinant as the sum of squared 2 × 2 minors of $B$, avoiding cancellation. In the optimizer it adds $10^{-24}$ under the square root and replaces depth inside the physical Jacobian by

$$
\bar Z=\tfrac12\left(Z+\sqrt{Z^2+0.2^2}\right)+0.1.
$$

This expression stays finite near/behind the camera during solver iterations. It is a guarded physical-Jacobian surrogate, not the derivative of the smoothed point projection. Final hard center depth and soft corner-depth constraints are checked separately.

The added cost is $(A/A_{\rm ref}-1)^2$. The optimizer reference uses the same guarded expression at the common nominal pose, so the nominal area residual is zero. Realized evaluation uses unguarded physical depth and a separate unguarded reference area, $A_{\rm ref}=0.0174932165991$ in normalized image-coordinate area. This is about 1.50785% of the full image rectangle. Area is reported only when the whole ellipsoid has positive depth; validity coverage is saved. It does not account for occlusion or image detection.

## Execution and evidence

The primary matrix has two previously inspected maneuver routes × three information modes (current CV, delayed CV, oracle) × three objectives. A 2 s nominal straight check and a 4 s displaced-initial-state recovery check add three runs each. Packet parameters remain 5 Hz publication, 0.2 s delay, 10% Bernoulli loss, seed 7, with the declared ideal bootstrap. Oracle is a diagnostic benchmark, not a causal information method. Shared CTRV and noisy-position fitting are not evaluated in this matrix.

[Run table](../results/framing-20261208/README.md) · [comparison figure](../results/framing-20261208/comparison.png) · [common-prefix metrics](../results/framing-20261208/common-prefix.json)

Failures remain in the matrix. When controllers stop at different times, the full-run error values have unequal coverage; use the saved common-prefix comparisons, while reporting completion separately. Rejected solver iterates are never applied. A stopped run does not demonstrate operation beyond its final accepted action.

The two route processes and short checks overlapped on a shared desktop. Solve/validation timings are descriptive, not isolated real-time benchmarks. Simulation waits while optimization runs, so computation delay is not injected into MuJoCo. The state is still advanced through thrust/torque-driven `mj_step`, never assigned from predicted positions.

## Reproduction

Run from `final_project` and choose new output directories:

```sh
.venv/bin/python -m pytest -q
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_objectives.json --scenario team_route --output outputs/framing/team_route
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_objectives.json --scenario smooth_lane_change --output outputs/framing/smooth_lane_change
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_nominal_check.json --output outputs/framing/straight_nominal
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_objectives.json --scenario straight --mode current_state_cv --duration 4 --output outputs/framing/straight_recovery
.venv/bin/python scripts/summarize_framing_study.py outputs/framing
```

Runner exit code 2 records at least one rejected solve; other conditions still run and the partial data are saved. Old configuration files and defaults remain available. The preceding whole-car study's numerical source was hash-checked and saved under `results/whole-car-20261208/source_snapshot/` before these changes.

## Recorded outcome

The archive contains **24 runs: 19 complete and five stopped**. All nominal/recovery checks and all nine smooth-lane-change runs complete. Four of nine team-route runs complete; all three oracle variants complete. All area samples have fully positive ellipsoid depth.

| Smooth route information | Fixed area-error RMS | Region area-error RMS | Region + area RMS |
|---|---:|---:|---:|
| Current CV | 0.175 | 0.595 | 0.237 |
| Delayed CV | 0.176 | 0.484 | 0.234 |
| Oracle | 0.171 | 0.808 | 0.227 |

These are dimensionless RMS errors of physical local ellipse area relative to its reference. All nine smooth runs have zero sampled whole-box FOV loss. Adding area cost substantially reduces size error relative to region-only, with nearly unchanged distance-to-region RMS (about 0.313 m). The matched fixed-reference controller still has smaller area and region errors in this scenario. This evidence supports the area term's intended effect, not general superiority of the set objective.

Team-route stops occur at 12.0 s (fixed/delayed), 11.0 s (region/current), 12.3 s (region/delayed), 11.1 s (region+area/current), and 12.0 s (region+area/delayed). The figure uses common durations of 11 s for current CV, 12 s for delayed CV and 18 s for oracle; completion remains a separate outcome. It would be misleading to compare each stopped run's full-record score against another controller's entire 18 s score without this coverage distinction.

Solve/validation p95 spans approximately 91–523 ms across the maneuver matrix on the shared desktop. This does not establish 10 Hz real-time execution. A tiny realized outer-region violation (maximum 3.10e-5 m below the altitude boundary) occurs in the fixed/delayed run; the magnitude matters alongside its sample fraction. The other archived sampled outer-region violations are zero, which still does not establish future feasibility.

## Failure diagnosis and next decision

Follow-up: the [outer-region feasibility experiment](outer-region-feasibility.md) implements the hard/soft comparison proposed below. This section preserves the diagnosis and decision at the end of the original framing study.

[Saved diagnosis](../results/framing-20261208/failure-diagnosis/summary.json) contains five frozen-state counterfactuals. Full original warm-start input/slack sequences were not stored, so these are cold-start experiments with the actual previous applied command preserved, rather than exact repeats of the original warm start.

For all five cases, fresh solves with the same constraints remain rejected at both 250 and 2,000 IPOPT iterations. Expanding **only** the outer-region bounds to ±1000 m yields accepted solutions in all five, with maximum constraint residual about 5.98e-8. Those solutions cross the original longitudinal boundary `r_x <= -3 m` by approximately 0.40–1.59 m; their minimum center depths remain above 5.39 m. No diagnostic command was applied to a plant.

This implicates the outer following region's compatibility with the current velocity, target prediction and attitude-limited response. It is not a proof of global NLP infeasibility or physical impossibility. Four stopped region cases are still inside the outer box but approach its forward boundary at roughly 4.22–5.90 m/s relative to the received CV prediction, with only 1.30–3.07 m longitudinal margin. Position membership alone does not establish that future positions can remain in the set. The fixed/delayed case is also slightly below the lower height boundary while descending.

The next design decision is **feasibility handling of the outer following region**, before broad weight tuning. A separate hard-versus-soft outer-region ablation, preserving explicit physical limits and reporting actual region/separation violations, can test whether following-envelope rigidity causes avoidable terminations. Braking/velocity-aware admissible regions are another way to address this mechanism. Neither is implemented or validated by the diagnostic bound expansion. Compute delay, additional loss seeds, noisy position fitting and broader routes remain separate follow-ups.

## Verification

The full test suite passes **77 tests**. Independent geometry tests verify the local area against a separate determinant identity, finite guarded derivatives, center/ground coordinate separation, nominal commands, region costs including terminal scaling, all accepted constraints, and rejected-solve behavior.

The [independent full archive audit](../results/framing-20261208/audit-full.json) passes **67,526 checks with zero errors**. All 24 records, including the five partial runs, were reintegrated through fresh MuJoCo plants: 3,104 applied control steps, maximum discrepancy 6.94e-18. Independent center/region/ellipse/corner reconstruction differs by at most 3.91e-14. All accepted predicted hard outer-region and center-depth constraints pass; this is consistent with later feedback infeasibility and small realized model errors. Hashes of both auditing scripts are recorded in the audit. All four experiment groups share identical numerical-source hashes; a source snapshot is archived.

To repeat audits or frozen-state diagnosis:

```sh
.venv/bin/python tools/audit_framing_results.py outputs/framing/straight_nominal outputs/framing/straight_recovery outputs/framing/team_route outputs/framing/smooth_lane_change --output outputs/framing/audit.json
.venv/bin/python tools/diagnose_framing_failures.py outputs/framing/team_route --output outputs/framing-diagnosis
```

The diagnostic tool only solves hypothetical frozen problems and never integrates their commands. Choose a fresh output location. None of this establishes hardware calibration, robust feasibility, stability or collision avoidance.

The [legacy regression check](../results/framing-20261208/legacy-regression.json) also reruns the original default current-CV controller for all 180 steps: state, input, quaternion and car-corner projection arrays remain bitwise identical to the preceding archive.
