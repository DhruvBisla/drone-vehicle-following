# Course narrative and evidence handoff

## Central question

Can an attitude-aware camera controller choose a useful filming position inside a following region, rather than pursue a prescribed point? The 13-state predictor and set-based cost act at different layers. The former predicts rigid-body/inner-loop motion and the camera attitude; the latter scores candidate control trajectories by preferred-region membership, image centering and optional image size. It does not add an independent viewpoint planner.

## Claims supported by the new records

**1. Removing the hidden fixed-offset velocity tether creates a matched set-objective comparison.** All three zero-delay controllers use the same relative-rate penalty, `v_d − v_car − omega J(p_d − c_car)`. Its norm equals the car-frame relative-position rate norm for planar target rotation and isotropic scaling. It vanishes at any relative equilibrium; at zero car yaw rate it becomes velocity matching. The region objective has no symbolic dependence on fixed-position or former fixed-offset velocity-reference parameters. Numerical objective/derivative, terminal-stage and regression tests protect this distinction.

**2. Free viewpoint selection creates a measurable tradeoff.** Across the two tested maneuvers, region reduces image-center RMS and command variation relative to the newly matched fixed comparator, but increases image-area error. On lane-change, adding area reduces region's area RMS from 0.2589 to 0.1407 and removes its sampled preferred departure. On weave, area RMS increases from 0.1963 to 0.2052 and center RMS also worsens. All six finish 18 s and keep the whole car visible at saved samples. The question is not whether one method has the smallest fixed-point error; it is how it trades location freedom, framing and control effort. There is no universal winner.

**3. Both set objectives can be combined with the existing prescribed-delay execution package on these cases.** Four new records use 200 ms prescribed waiting, application-time prediction, physical-time warm shifts and two-stage input blocking. All finish 18 s. Lane-change again benefits from area, while weave again has worse center/area/command variation and a larger preferred departure. Fresh 2 ms replay finds positive hard-state margins throughout waiting and execution. Preferred and outer boxes are soft operating conditions and must be reported separately from hard physical bounds. This demonstrates a finite combination, not real-time performance, continuous safety or recursive feasibility.

## Keep context separate

Earlier predictor-to-MuJoCo input comparisons motivate the shared accurate predictor; they do not verify hardware parameters. Earlier fixed-shot CV/oracle/CTRV experiments explain the choice of causal CTRV, but are not set-objective performance evidence. Earlier fixed-shot delays do not substitute for the four new set-delay records. Comparison with zero delay changes latency, update cadence and the feasible input sequence subset together, so it is not an isolated latency ablation.

The effective channel is immediate observation every 100 ms without noise/loss/delay; CTRV estimates turn rate from consecutive received headings and begins at zero. Future truth is used only for evaluation. Area optimization uses a guarded local-Jacobian ellipse with reference 0.017229992083657594, while realized area uses the corresponding unguarded physical approximation with reference 0.017493216599137724. Both center on the car body, not its ground origin; neither is an exact silhouette.

## Minimal figures and tables

- Core viewpoint selection: `../set-objective-20261209/viewpoints.pdf`; actual car-frame trajectories, preferred/outer boxes, common initialization and nominal fixed point.
- Core framing tradeoff: `../set-objective-20261209/framing.pdf`; same saved-state windows and area target. Use the six-row core table in its `comparison.md` if space is tighter.
- Execution extension: four-row table in this archive's `comparison.md`, with `viewpoints.pdf` / `framing.pdf` as detailed evidence. Prefer a small results table over another large full-history plot in a five-page report.

The zoom axes in each figure are shared across routes and contain all saved extrema. All unfavorable outcomes remain. Every record is full length, so the primary tables have equal exposure; startup and continuation tables are available without selecting a favorable interval. No figure is a fabricated desired-state demo.

## Practical conclusion

Use the set formulation as the project method, report fixed as the matched point-following comparator, and treat the area term as an explicit route-dependent tradeoff. Both set variants are valid finite-study outcomes. If a single area-enabled example is shown for illustration, accompany it with the weave counterexample rather than calling it globally better. Do not change weights or select a new mechanism to erase the adverse outcome. The current offline solver timing does not meet a demonstrated real-time deadline: median walltime is about 216–225 ms under two concurrent route workers, with most solves above 200 ms and wrapper overhead excluded.

The numerical scope is complete. Main project chat owns report integration, teammate math coordination and any authorized actual-state demo. No site publication or course submission is performed here.
