# Frozen prospective-route evaluation

22/22 complete; all22 planned records retained. Data integrity: PASS.

All values below cover each run's full observed record; completion is separate. Objective comparisons on equal duration are retained in `analysis.json`. Seeds only vary packet loss; they are not distinct physical models.

| Group | Objective / information | Steps | Box outside FOV | Area relative RMS | Standoff RMS [m] | Soft outer max [m] | Actual tilt overrun [deg, 2 ms] |
|---|---|---:|---:|---:|---:|---:|---:|
| speed_weave/delayed-seed-11 | framing_region / delayed_state_cv | 180/180 | 0.00% | 1.589 | 3.273 | 0.0000 | 0.00000 |
| speed_weave/delayed-seed-11 | framing_fixed / delayed_state_cv | 180/180 | 0.00% | 0.194 | 0.867 | 0.0000 | 0.00000 |
| speed_weave/delayed-seed-11 | framing_region_area / delayed_state_cv | 180/180 | 0.00% | 0.315 | 1.492 | 0.0000 | 0.00000 |
| speed_weave/delayed-seed-29 | framing_region / delayed_state_cv | 180/180 | 0.00% | 1.608 | 3.295 | 0.0000 | 0.00000 |
| speed_weave/delayed-seed-29 | framing_fixed / delayed_state_cv | 180/180 | 0.00% | 0.194 | 0.860 | 0.0000 | 0.00000 |
| speed_weave/delayed-seed-29 | framing_region_area / delayed_state_cv | 180/180 | 0.00% | 0.313 | 1.488 | 0.0000 | 0.00000 |
| speed_weave/delayed-seed-47 | framing_region / delayed_state_cv | 180/180 | 0.00% | 1.545 | 3.261 | 0.0000 | 0.00000 |
| speed_weave/delayed-seed-47 | framing_fixed / delayed_state_cv | 180/180 | 0.00% | 0.194 | 0.868 | 0.0000 | 0.00000 |
| speed_weave/delayed-seed-47 | framing_region_area / delayed_state_cv | 180/180 | 0.00% | 0.318 | 1.497 | 0.0000 | 0.00000 |
| speed_weave/anchors | framing_region / current_state_cv | 180/180 | 0.00% | 1.633 | 3.456 | 0.0000 | 0.00000 |
| speed_weave/anchors | framing_region / perfect_lookahead | 180/180 | 0.00% | 0.576 | 2.364 | 0.0000 | 0.00000 |
| constant_radius_turn/delayed-seed-11 | framing_region / delayed_state_cv | 180/180 | 0.00% | 1.268 | 3.490 | 0.0000 | 0.00000 |
| constant_radius_turn/delayed-seed-11 | framing_fixed / delayed_state_cv | 180/180 | 0.00% | 0.188 | 0.788 | 0.0000 | 0.00000 |
| constant_radius_turn/delayed-seed-11 | framing_region_area / delayed_state_cv | 180/180 | 0.00% | 0.683 | 1.991 | 0.0000 | 0.00000 |
| constant_radius_turn/delayed-seed-29 | framing_region / delayed_state_cv | 180/180 | 0.00% | 1.314 | 3.585 | 0.0000 | 0.00000 |
| constant_radius_turn/delayed-seed-29 | framing_fixed / delayed_state_cv | 180/180 | 0.00% | 0.188 | 0.788 | 0.0000 | 0.00000 |
| constant_radius_turn/delayed-seed-29 | framing_region_area / delayed_state_cv | 180/180 | 0.00% | 0.675 | 1.975 | 0.0000 | 0.00000 |
| constant_radius_turn/delayed-seed-47 | framing_region / delayed_state_cv | 180/180 | 0.00% | 1.289 | 3.533 | 0.0000 | 0.00000 |
| constant_radius_turn/delayed-seed-47 | framing_fixed / delayed_state_cv | 180/180 | 0.00% | 0.188 | 0.788 | 0.0000 | 0.00000 |
| constant_radius_turn/delayed-seed-47 | framing_region_area / delayed_state_cv | 180/180 | 0.00% | 0.682 | 1.991 | 0.0000 | 0.00000 |
| constant_radius_turn/anchors | framing_region / current_state_cv | 180/180 | 0.00% | 2.011 | 4.399 | 0.0000 | 0.00000 |
| constant_radius_turn/anchors | framing_region / perfect_lookahead | 180/180 | 0.00% | 0.372 | 2.535 | 0.0000 | 0.00000 |

Actual altitude/speed/attitude/center-depth margins and actuator limits are reported independently in `analysis.json`; physical state violations do not invalidate faithfully recorded evidence. Two new deterministic routes and three loss seeds are a limited prospective test, not a general robustness proof. No controller parameters were retuned.
