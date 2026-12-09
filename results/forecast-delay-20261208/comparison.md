# Forecast plus200ms execution package

4/4 complete; 35,464 checks pass. Primary comparison: CV vs CTRV within the same200ms aligned/blocked package.

| Route | Forecast | Duration [s] | Updates | Bearing RMS full/startup/continuation [deg] | Full position RMS [m] | FOV loss [%] | Area RMS | Min actual tilt/depth [deg/m] |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| smooth_lane_change | Current CV | 18.0 | 89 | 6.8941/6.5684/6.9838 | 1.4511 | 0.0000 | 0.0254 | 29.061/12.150 |
| smooth_lane_change | Causal CTRV | 18.0 | 89 | 3.5711/4.6261/3.2093 | 0.7631 | 0.0000 | 0.0206 | 16.230/12.141 |
| speed_weave | Current CV | 18.0 | 89 | 10.6232/6.0426/11.5978 | 2.2486 | 0.0000 | 0.1002 | 24.508/11.443 |
| speed_weave | Causal CTRV | 18.0 | 89 | 6.5532/5.3955/6.8460 | 1.4438 | 0.0000 | 0.0865 | 14.550/11.429 |

Actual margins use full observed2ms coverage, potentially unequal for failures. FOV/area use100ms samples. Startup0<=t<4; continuation4<=t<=end is not steady state. Shared-prefix metrics below are primary for pairwise quality comparisons.

| Route | Shared duration [s] | Forecast | Window | Bearing RMS [deg] | Position RMS [m] | FOV loss [%] | Area RMS | Acceleration-command change RMS [m/s³] |
|---|---:|---|---|---:|---:|---:|---:|---:|
| smooth_lane_change | 18.0 | Current CV | full | 6.8941 | 1.4511 | 0.0000 | 0.0254 | 0.8058 |
| smooth_lane_change | 18.0 | Current CV | startup | 6.5684 | 1.3896 | 0.0000 | 0.0212 | 1.2550 |
| smooth_lane_change | 18.0 | Current CV | continuation | 6.9838 | 1.4680 | 0.0000 | 0.0265 | 0.6203 |
| smooth_lane_change | 18.0 | Causal CTRV | full | 3.5711 | 0.7631 | 0.0000 | 0.0206 | 3.3130 |
| smooth_lane_change | 18.0 | Causal CTRV | startup | 4.6261 | 0.9819 | 0.0000 | 0.0214 | 6.8310 |
| smooth_lane_change | 18.0 | Causal CTRV | continuation | 3.2093 | 0.6885 | 0.0000 | 0.0204 | 0.8832 |
| speed_weave | 18.0 | Current CV | full | 10.6232 | 2.2486 | 0.0000 | 0.1002 | 1.5635 |
| speed_weave | 18.0 | Current CV | startup | 6.0426 | 1.3530 | 0.0000 | 0.0562 | 1.6753 |
| speed_weave | 18.0 | Current CV | continuation | 11.5978 | 2.4436 | 0.0000 | 0.1096 | 1.5301 |
| speed_weave | 18.0 | Causal CTRV | full | 6.5532 | 1.4438 | 0.0000 | 0.0865 | 4.6352 |
| speed_weave | 18.0 | Causal CTRV | startup | 5.3955 | 1.2009 | 0.0000 | 0.0426 | 8.0959 |
| speed_weave | 18.0 | Causal CTRV | continuation | 6.8460 | 1.5055 | 0.0000 | 0.0954 | 2.9827 |

Command change uses differences of actually held100ms inputs divided by100ms, including zeros inside200ms holds; it is not physical jerk.

| Route | Forecast | Application position RMS/max [m] | Application attitude RMS/max [deg] | Accepted block equality max | Solve median/p95 [ms] |
|---|---|---:|---:|---:|---:|
| smooth_lane_change | Current CV | 0.000136/0.000219 | 0.004990/0.009503 | 7.7e-34 | 118.3/127.4 |
| smooth_lane_change | Causal CTRV | 0.000252/0.000588 | 0.013465/0.089465 | 7.7e-34 | 118.2/129.6 |
| speed_weave | Current CV | 0.000229/0.000453 | 0.007713/0.015017 | 7.7e-34 | 118.4/140.3 |
| speed_weave | Causal CTRV | 0.000441/0.000805 | 0.017976/0.102292 | 7.7e-34 | 119.7/153.8 |

Waiting errors compare20ms predictor samples against fresh2ms physical replay; application is the waiting endpoint. All13 states include body omega and persistent yaw reference. Waiting constraints are diagnostic only; actual phase margins are recorded separately. All accepted block equalities are included in the solver residual gate.

## Zero-delay context only

The following records differ in latency, update cadence and blocking together. Their difference is not a pure latency effect. No new zero-delay runs were executed.

| Route | Forecast | Zero-delay duration [s] | Full bearing RMS [deg] | Full FOV loss [%] |
|---|---|---:|---:|---:|
| smooth_lane_change | Current CV | 18.0 | 6.0879 | 0.00 |
| smooth_lane_change | Causal CTRV | 18.0 | 2.4370 | 0.00 |
| speed_weave | Current CV | 18.0 | 9.2625 | 0.00 |
| speed_weave | Causal CTRV | 18.0 | 4.4239 | 0.00 |

Effective communication delay0/drop0/pub1; prescribed computation wait200ms/update200ms; N20 at100ms withq2 blocks. Initial hover0–0.2s. Frozen submission forecast has23 states;21 are sliced fromapplication onward. Source config fields are overridden by injected channels. Solver walltime includes concurrent-job contention and excludes wrapper overhead; prescribed timing is not achieved real-time performance.
