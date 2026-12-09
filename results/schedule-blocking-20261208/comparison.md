# Final schedule-consistency ablation

8/8 new records complete; all8 retained. 51,360 audit checks pass.

The same physical parameters, bounds, weights and100ms cost remain fixed. Input-block equalities are new constraints. B/C blocks follow their common application schedule; C has zero computation latency and is a causal comparator, not a deployable delayed controller.

| Information | Arm | Schedule [ms] | Duration, old→blocked [s] | Common duration [s] | FOV loss, old→blocked [%] | Area RMS, old→blocked | Min tilt margin, old→blocked [deg] | Min depth margin, old→blocked [m] |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| current_state_cv | B | 300 | 18.0→18.0 | 18.0 | 32.04→6.08 | 9.756→2.522 | -1.92435→-0.02768 | 1.73280→3.79206 |
| current_state_cv | C | 300 | 18.0→18.0 | 18.0 | 21.55→8.29 | 2.113→2.664 | 2.46990→1.18096 | 4.89675→4.07041 |
| delayed_state_cv | B | 300 | 14.4→18.0 | 14.4 | 14.48→9.66 | 3.573→3.898 | -2.97648→0.04863 | 3.15129→3.35842 |
| delayed_state_cv | C | 300 | 16.8→18.0 | 16.8 | 10.65→6.51 | 4.244→2.501 | 1.05371→-0.01316 | 3.16176→3.86387 |
| current_state_cv | B | 200 | 18.0→18.0 | 18.0 | 8.84→6.63 | 2.035→2.354 | -0.27728→0.21816 | 4.52102→3.98031 |
| current_state_cv | C | 200 | 18.0→18.0 | 18.0 | 6.08→8.84 | 1.877→2.121 | 3.50646→-0.09969 | 5.04338→4.98214 |
| delayed_state_cv | B | 200 | 18.0→18.0 | 18.0 | 8.84→6.63 | 2.748→2.202 | 1.15766→0.94977 | 3.44371→4.12397 |
| delayed_state_cv | C | 200 | 18.0→18.0 | 18.0 | 6.63→5.52 | 2.067→1.601 | 0.98643→1.35618 | 4.04977→4.63474 |

FOV/area use matched prefix duration; actual minimum margins above use all observed samples and thus can have different exposure. Full tracking, soft outer-region departures, solve walltime, application/held-block errors and per-phase2ms actual margins are in comparison.json.

| Information | Arm | Schedule [ms] | Full duration [s] | Full box FOV loss [%] | Full soft outer max [m] | Solve median/p95 [ms] | Plan/held endpoint attitude RMS [deg] |
|---|---|---:|---:|---:|---:|---:|---:|
| current_state_cv | B blocked | 300 | 18.0 | 6.08 | 0.031 | 272.9/803.5 | 0.0688/0.0688 |
| current_state_cv | C blocked | 300 | 18.0 | 8.29 | 2.382 | 286.0/703.3 | 0.0565/0.0565 |
| delayed_state_cv | B blocked | 300 | 18.0 | 7.73 | 0.553 | 309.0/633.8 | 0.0786/0.0786 |
| delayed_state_cv | C blocked | 300 | 18.0 | 6.08 | 0.086 | 284.0/661.8 | 0.0548/0.0548 |
| current_state_cv | B blocked | 200 | 18.0 | 6.63 | 0.677 | 256.3/734.6 | 0.0669/0.0669 |
| current_state_cv | C blocked | 200 | 18.0 | 8.84 | 1.185 | 280.2/625.6 | 0.0648/0.0648 |
| delayed_state_cv | B blocked | 200 | 18.0 | 6.63 | 0.000 | 253.3/696.6 | 0.0605/0.0605 |
| delayed_state_cv | C blocked | 200 | 18.0 | 5.52 | 0.245 | 267.5/742.1 | 0.0547/0.0547 |

Solve walltime excludes wrapper, propagation and simulation; concurrent desktop load is uncontrolled. Historical100ms exceedance fields are nominal100ms indicators, not actual update-period deadline misses. Real-time deployment and hardware validation remain outside this course result.
