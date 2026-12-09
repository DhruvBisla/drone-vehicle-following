# Selecting a viewpoint through set-based camera-aware control

All 6/6 records complete18s; 143,604 independent checks pass, 1,080 held-input intervals replayed.

## What does freedom to select a viewpoint change?

Compared with the new matched fixed comparator, region control improves image centering and lowers acceleration-command variation on both routes. It selects different car-frame positions, while image size deviates more from the common rear target. Thus completion and visibility alone do not identify a winner.

| Route | Objective | Duration [s] | Center RMS [FOV-normalized] | Area relative RMS | Preferred distance RMS [m] | Preferred outside [%] | Whole-box FOV loss [%] | Command-change RMS [m/s³] |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| smooth_lane_change | Fixed (matched) | 18.0 | 0.0979 | 0.0161 | 0.0000 | 0.0000 | 0.0000 | 2.5520 |
| smooth_lane_change | Region | 18.0 | 0.0475 | 0.2589 | 0.0621 | 14.3646 | 0.0000 | 0.7150 |
| smooth_lane_change | Region + area | 18.0 | 0.0328 | 0.1407 | 0.0000 | 0.0000 | 0.0000 | 0.7063 |
| speed_weave | Fixed (matched) | 18.0 | 0.2102 | 0.0609 | 0.0000 | 0.0000 | 0.0000 | 3.4460 |
| speed_weave | Region | 18.0 | 0.0851 | 0.1963 | 0.0000 | 0.0000 | 0.0000 | 1.1282 |
| speed_weave | Region + area | 18.0 | 0.1072 | 0.2052 | 0.0000 | 0.0000 | 0.0000 | 1.1530 |

Whole-camera/region metrics use100ms actual-state samples; the common area target is the unguarded local-Jacobian ellipse at the nominal rear pose. Input-change per100ms is a command variation measure, not measured physical jerk. First change is relative to initial hover. All above records have equal18s exposure.

## Does area regularization resolve the size tradeoff?

Only partly, and differently across routes. On lane-change, region+area reduces area RMS from0.2589 to0.1407, reduces center error, and eliminates the sampled preferred-box departure. On weave, it slightly worsens both area RMS (0.1963 to0.2052) and center RMS (0.0851 to0.1072), with a small command-variation increase. Fixed retains the lowest area error on both routes. These are retained negative results, not a basis for retuning weights.

The added area term is a finite-horizon prediction objective. It does not guarantee monotonic improvement of realized closed-loop unguarded area across different evolving trajectories; prediction/attitude coupling, forecast error, other costs and local NLP solutions remain possible contributors. This comparison does not isolate one cause for the weave regression.

## Is the observed motion physically consistent?

| Route | Objective | Minimum altitude margin [m] | Speed margin [m/s] | Roll/pitch margin [deg] | Center-depth margin [m] | Max soft outer excursion [m] |
|---|---|---:|---:|---:|---:|---:|
| smooth_lane_change | Fixed (matched) | 4.3412 | 9.2474 | 15.6435 | 12.1567 | 0.0000 |
| smooth_lane_change | Region | 4.3457 | 9.3348 | 28.5461 | 12.2405 | 0.0000 |
| smooth_lane_change | Region + area | 4.3457 | 9.3467 | 28.9724 | 12.2405 | 0.0000 |
| speed_weave | Fixed (matched) | 4.3396 | 9.0837 | 13.9137 | 11.6466 | 0.0000 |
| speed_weave | Region | 4.3457 | 9.8504 | 23.6064 | 11.6350 | 0.0000 |
| speed_weave | Region + area | 4.1821 | 9.6359 | 24.5512 | 11.0783 | 0.0000 |

Actual hard-state margins are from fresh2ms MuJoCo reintegration over each full observed record; all are positive here, with no contact or hard actuator limit exceedance. Center depth uses linear interpolation of the100ms recorded car trajectory. Preferred membership is soft and separate: region lane-change leaves it at26/181 samples (14.36%), t14.2–16.7s inclusive, maximum distance0.22697m; outside means Euclidean distance to the box >1e-5m. Sampling is not a continuous-time safety or recursive-feasibility proof.

## Window checks and numerical cost evidence

| Route | Objective | Window | Center RMS | Area RMS | Preferred distance RMS [m] | Command-change RMS [m/s³] |
|---|---|---|---:|---:|---:|---:|
| smooth_lane_change | Fixed (matched) | full | 0.0979 | 0.0161 | 0.0000 | 2.5520 |
| smooth_lane_change | Fixed (matched) | startup | 0.1351 | 0.0186 | 0.0000 | 5.2908 |
| smooth_lane_change | Fixed (matched) | continuation | 0.0845 | 0.0153 | 0.0000 | 0.6126 |
| smooth_lane_change | Region | full | 0.0475 | 0.2589 | 0.0621 | 0.7150 |
| smooth_lane_change | Region | startup | 0.0442 | 0.0664 | 0.0000 | 1.2547 |
| smooth_lane_change | Region | continuation | 0.0483 | 0.2912 | 0.0704 | 0.4555 |
| smooth_lane_change | Region + area | full | 0.0328 | 0.1407 | 0.0000 | 0.7063 |
| smooth_lane_change | Region + area | startup | 0.0494 | 0.0611 | 0.0000 | 1.2685 |
| smooth_lane_change | Region + area | continuation | 0.0262 | 0.1561 | 0.0000 | 0.4262 |
| speed_weave | Fixed (matched) | full | 0.2102 | 0.0609 | 0.0000 | 3.4460 |
| speed_weave | Fixed (matched) | startup | 0.2095 | 0.0344 | 0.0000 | 6.3422 |
| speed_weave | Fixed (matched) | continuation | 0.2104 | 0.0665 | 0.0000 | 1.9430 |
| speed_weave | Region | full | 0.0851 | 0.1963 | 0.0000 | 1.1282 |
| speed_weave | Region | startup | 0.0932 | 0.1588 | 0.0000 | 1.5023 |
| speed_weave | Region | continuation | 0.0826 | 0.2057 | 0.0000 | 0.9959 |
| speed_weave | Region + area | full | 0.1072 | 0.2052 | 0.0000 | 1.1530 |
| speed_weave | Region + area | startup | 0.1002 | 0.1458 | 0.0000 | 1.5237 |
| speed_weave | Region + area | continuation | 0.1091 | 0.2192 | 0.0000 | 1.0227 |

Frozen windows: full0..18, startup0<=t<4, continuation4<=t<=18; continuation is not called steady. Partial-run comparisons would use their common physical prefix; none were partial here.

| Route | Objective | Mean position/region cost | Relative-velocity cost | Center cost | Area cost |
|---|---|---:|---:|---:|---:|
| smooth_lane_change | Fixed (matched) | 1.95679 | 0.32052 | 0.28201 | 0.00000 |
| smooth_lane_change | Region | 0.03947 | 0.38370 | 0.06812 | 0.00000 |
| smooth_lane_change | Region + area | 0.00000 | 0.29937 | 0.03119 | 0.42981 |
| speed_weave | Fixed (matched) | 6.93768 | 1.04294 | 1.34971 | 0.00000 |
| speed_weave | Region | 0.00019 | 1.26728 | 0.24303 | 0.00000 |
| speed_weave | Region + area | 0.00161 | 1.21870 | 0.34322 | 0.98607 |

These are means of independently reconstructed accepted-horizon costs, including terminal factors and actual optimized slacks; they are not a common cross-objective performance score or realized-stage cumulative cost. All10 components per accepted plan are in case-audit.json; maximum full-objective reconstruction discrepancy is below3e-14.

| Route | Objective | Solve median / p95 / max [ms] | Nominal100ms exceedance [%] |
|---|---|---:|---:|
| smooth_lane_change | Fixed (matched) | 106.5 / 117.8 / 2923.5 | 100.0 |
| smooth_lane_change | Region | 218.6 / 340.9 / 2950.8 | 100.0 |
| smooth_lane_change | Region + area | 223.7 / 241.6 / 3048.7 | 100.0 |
| speed_weave | Fixed (matched) | 107.3 / 136.8 / 2905.5 | 100.0 |
| speed_weave | Region | 218.7 / 349.4 / 2993.3 | 100.0 |
| speed_weave | Region + area | 207.7 / 254.5 / 3064.0 | 100.0 |

Two route workers ran concurrently, with brief test activity during execution. Walltime is machine/load dependent and excludes wrapper overhead. Prescribed computation latency was zero; these walltimes are not a real-time demonstration or reproducible injected delay.

## Scope and next decision

The13state predictor is a shared dynamics layer; set-based costs are the objective layer. Earlier predictor-to-MuJoCo checks support the shared model, and earlier fixed-shot forecast diagnostics motivate causal CTRV. Neither substitutes for these six new set-objective records. Communication here is ideal (every100ms,zero delay/loss), first estimated turn rate zero. Both routes were used previously. This is not hardware sim-to-real closure or a broad robustness claim.

No universally dominant objective is established. Region+area is a reasonable camera-aware candidate to review for the bounded200ms combination because it expresses both set membership and image size and stays in the preferred box here; the weave area/center regression and higher area error than fixed must remain explicit. No default switch or extra delay run follows automatically.

Figures: viewpoints.png/pdf shows actual car-frame trajectories with common initial/nominal point and soft boxes; framing.png/pdf shows center, common area ratio and command variation on shared axes. Insets are descriptive zooms of the same saved trajectories, not selected evaluation windows.
