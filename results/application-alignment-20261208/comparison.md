# Application-time alignment: frozen matched comparison

New physical records: 12/18 full. Condition counts with shared zeros: A 2/8; B 7/8; C 7/8; D 0/4.

A: stale + legacy warm shift. B: application alignment + physical-time warm shift. C: fresh feedback, zero latency, matched cadence and first application. D: stale + physical-time warm shift. All keep the original unblocked100ms input plan.

| Information | Arm | Schedule [ms] | Duration [s] | Box outside FOV [%] | Area RMS | Standoff RMS [m] | Soft outer max [m] | Min actual tilt margin [deg] | Min depth margin [m] |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| current_state_cv | A | 0 | 18.0 | 2.76 | 1.821 | 3.597 | 1.642 | 0.31815 | 5.11261 |
| current_state_cv | A | 100 | 12.5 | 3.97 | 1.735 | 3.842 | 2.097 | 1.32499 | 5.26276 |
| current_state_cv | A | 200 | 12.2 | 6.50 | 1.575 | 3.833 | 2.262 | 2.04759 | 4.68363 |
| current_state_cv | A | 300 | 6.6 | 20.90 | 0.494 | 6.116 | 0.000 | 5.13592 | 8.58803 |
| current_state_cv | B | 0 | 18.0 | 2.76 | 1.821 | 3.597 | 1.642 | 0.31815 | 5.11261 |
| current_state_cv | B | 100 | 18.0 | 7.73 | 2.128 | 3.930 | 1.211 | 0.61917 | 4.94192 |
| current_state_cv | B | 200 | 18.0 | 8.84 | 2.035 | 4.303 | 1.041 | -0.27728 | 4.52102 |
| current_state_cv | B | 300 | 18.0 | 32.04 | 9.756 | 7.390 | 5.193 | -1.92435 | 1.73280 |
| current_state_cv | C | 0 | 18.0 | 2.76 | 1.821 | 3.597 | 1.642 | 0.31815 | 5.11261 |
| current_state_cv | C | 100 | 18.0 | 2.21 | 1.745 | 3.597 | 1.535 | 0.51831 | 4.81354 |
| current_state_cv | C | 200 | 18.0 | 6.08 | 1.877 | 3.499 | 1.446 | 3.50646 | 5.04338 |
| current_state_cv | C | 300 | 18.0 | 21.55 | 2.113 | 6.634 | 1.607 | 2.46990 | 4.89675 |
| current_state_cv | D | 200 | 12.2 | 4.07 | 1.311 | 3.833 | 2.413 | -0.12541 | 5.01850 |
| current_state_cv | D | 300 | 9.6 | 32.99 | 1.647 | 7.378 | 0.000 | -1.43088 | 5.52588 |
| delayed_state_cv | A | 0 | 18.0 | 5.52 | 2.439 | 4.182 | 0.779 | 1.24264 | 3.89754 |
| delayed_state_cv | A | 100 | 17.2 | 14.45 | 2.915 | 5.352 | 1.205 | 0.81152 | 3.48074 |
| delayed_state_cv | A | 200 | 16.0 | 24.84 | 37.012 | 5.521 | 1.031 | -3.67313 | -1.30347 |
| delayed_state_cv | A | 300 | 6.3 | 23.44 | 0.518 | 6.699 | 0.000 | 4.01311 | 8.58803 |
| delayed_state_cv | B | 0 | 18.0 | 5.52 | 2.439 | 4.182 | 0.779 | 1.24264 | 3.89754 |
| delayed_state_cv | B | 100 | 18.0 | 7.18 | 2.780 | 4.596 | 0.695 | 1.44746 | 3.48460 |
| delayed_state_cv | B | 200 | 18.0 | 8.84 | 2.748 | 6.173 | 0.052 | 1.15766 | 3.44371 |
| delayed_state_cv | B | 300 | 14.4 | 14.48 | 3.573 | 4.752 | 0.000 | -2.97648 | 3.15129 |
| delayed_state_cv | C | 0 | 18.0 | 5.52 | 2.439 | 4.182 | 0.779 | 1.24264 | 3.89754 |
| delayed_state_cv | C | 100 | 18.0 | 6.08 | 2.431 | 4.286 | 0.752 | 1.24062 | 3.92583 |
| delayed_state_cv | C | 200 | 18.0 | 6.63 | 2.067 | 3.994 | 0.532 | 0.98643 | 4.04977 |
| delayed_state_cv | C | 300 | 16.8 | 10.65 | 4.244 | 5.112 | 0.108 | 1.05371 | 3.16176 |
| delayed_state_cv | D | 200 | 12.8 | 10.08 | 9.350 | 4.367 | 2.033 | 0.73224 | 1.95182 |
| delayed_state_cv | D | 300 | 8.7 | 40.91 | 0.575 | 9.017 | 3.706 | 0.77135 | 8.58803 |

Full-record quality above has unequal duration. Pairwise same-duration comparisons and per-information global common prefixes are in comparison.json. Common prefixes across A/B/C delays: current_state_cv 6.6s, delayed_state_cv 6.3s.

Negative actual margins mean sampled violation, independently of successful solver termination. Actual phase diagnostics distinguish initial hover, old input executing while the next result is pending, and no pending job. Predicted20ms waiting margins are not enforced constraints or a2ms safety audit.

Wall-time solve/validation measurements exclude wrapper and propagation overhead. The old deadline field is labeled nominal100ms exceedance here; it does not establish actual-period deadline misses or real-time operation.
