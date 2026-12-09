# First prospective route/seed evaluation

**22/22 complete**, with no controller retuning. The protocol froze two new analytic routes (`speed_weave`, `constant_radius_turn`), three loss seeds (11, 29, 47), three delayed-CV objectives, and four region/current-CV/oracle anchors before execution. All routes request 18 s. The accurate smoothed 13-state predictor, costs, constraints and hard-clipped physical plant remain fixed.

[Protocol](protocol.json) · [All conditions](comparison.md) · [Analysis and audit](analysis.json) · [Validation summary](validation.json) · [Interpretation and reproduction](../../docs/generalization-and-delay.md)

All recorded whole-box FOV loss and soft-outer excursions are zero. The 161,710 audit checks pass, including fresh replay of 3,960 actual control intervals and a separate 2 ms replay covering 198,000 physics steps. No sampled actual altitude/speed/roll-pitch/center-depth bound violations are observed. Actual margins are separate from accepted predicted constraints and actual hard actuator limits. The minimum attitude margin is 1.957 degrees. Vehicle-center depth between control samples uses linear interpolation of the saved vehicle positions.

Area cost improves region-only size regulation on every tested new-route/seed pair, while fixed-reference area error remains lower. These two routes are smoother than the original aggressive team route; three seeds are insufficient to claim general robustness. This first evaluation is preserved. Any later tuning must treat these as development data.

`source_snapshot` plus the hashes in `protocol.json` retain the frozen runner/numerical source. `analysis_snapshot` and `analysis-manifest.json` retain the analysis, audit and timing-test sources. `tests.log` records 253 passing tests. Each group stores all trajectories, decision logs, communication histories, metrics and `*-physics-audit.npz` samples. All original development results remain untouched; legacy route arrays are bitwise unchanged by the added route branches.
