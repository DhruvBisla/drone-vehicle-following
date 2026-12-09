# Forecast transfer on varying routes

4/4 complete; 40,764 independent checks pass.

| Route | Forecast | Observed duration [s] | Bearing RMS full/startup/continuation [deg] | Position RMS full [m] | FOV loss [%] | Area RMS | Min actual tilt/depth margin [deg/m] |
|---|---|---:|---:|---:|---:|---:|---:|
| smooth_lane_change | Current CV | 18.0 | 6.0879/5.7945/6.1686 | 1.2790 | 0.0000 | 0.0191 | 28.563/12.173 |
| smooth_lane_change | Causal CTRV | 18.0 | 2.4370/3.2485/2.1517 | 0.5219 | 0.0000 | 0.0163 | 15.648/12.152 |
| speed_weave | Current CV | 18.0 | 9.2625/5.5066/10.0762 | 1.9529 | 0.0000 | 0.0721 | 23.868/11.680 |
| speed_weave | Causal CTRV | 18.0 | 4.4239/3.8628/4.5705 | 0.9839 | 0.0000 | 0.0618 | 13.928/11.632 |

Startup includes0<=t<4; continuation includes4<=t<=observed end, not steady state. Whole-camera metrics use100ms samples. Actual margins use full observed2ms replay, potentially unequal exposure if a run fails. No zero-error/safety claim follows from completion.

| Route | Shared duration [s] | Forecast | Window | Bearing RMS [deg] | Position RMS [m] | FOV loss [%] | Area RMS | Acceleration-command change RMS [m/s³] |
|---|---:|---|---|---:|---:|---:|---:|---:|
| smooth_lane_change | 18.0 | Current CV | full | 6.0879 | 1.2790 | 0.0000 | 0.0191 | 0.6544 |
| smooth_lane_change | 18.0 | Current CV | startup | 5.7945 | 1.2218 | 0.0000 | 0.0160 | 1.1003 |
| smooth_lane_change | 18.0 | Current CV | continuation | 6.1686 | 1.2948 | 0.0000 | 0.0198 | 0.4525 |
| smooth_lane_change | 18.0 | Causal CTRV | full | 2.4370 | 0.5219 | 0.0000 | 0.0163 | 2.5550 |
| smooth_lane_change | 18.0 | Causal CTRV | startup | 3.2485 | 0.6908 | 0.0000 | 0.0187 | 5.2977 |
| smooth_lane_change | 18.0 | Causal CTRV | continuation | 2.1517 | 0.4629 | 0.0000 | 0.0156 | 0.6119 |
| speed_weave | 18.0 | Current CV | full | 9.2625 | 1.9529 | 0.0000 | 0.0721 | 1.2095 |
| speed_weave | 18.0 | Current CV | startup | 5.5066 | 1.2034 | 0.0000 | 0.0395 | 1.4044 |
| speed_weave | 18.0 | Current CV | continuation | 10.0762 | 2.1177 | 0.0000 | 0.0789 | 1.1478 |
| speed_weave | 18.0 | Causal CTRV | full | 4.4239 | 0.9839 | 0.0000 | 0.0618 | 3.4512 |
| speed_weave | 18.0 | Causal CTRV | startup | 3.8628 | 0.8581 | 0.0000 | 0.0336 | 6.3518 |
| speed_weave | 18.0 | Causal CTRV | continuation | 4.5705 | 1.0167 | 0.0000 | 0.0677 | 1.9458 |

Input variation is command difference per100ms, not physical jerk. The first delta is relative to initial hover. The common rear ellipsoid-area target is unchanged.

| Route | Forecast | Offline full car2s endpoint RMS [m] | Offline full shot2s endpoint RMS [m] | Used yaw-rate RMS error [rad/s] |
|---|---|---:|---:|---:|
| smooth_lane_change | Current CV | 1.1394 | 1.6287 | 0.12149 |
| smooth_lane_change | Causal CTRV | 0.5056 | 1.1471 | 0.01566 |
| speed_weave | Current CV | 1.4755 | 2.6842 | 0.17692 |
| speed_weave | Causal CTRV | 0.9789 | 2.4071 | 0.01936 |

Offline forecast diagnostics cover all180 submissions independently of closed-loop success. Future truth/analytic derivatives are evaluation-only; neither controller receives them. CV may log a source yaw-rate estimate but does not use it. Both speed and curvature change, so this is a finite transfer check, not pure-curvature isolation or a held-out-route claim.

| Route | Forecast | Solve median/p95/max [ms] | Nominal100ms exceedance [%] | Soft outer departure [%] |
|---|---|---:|---:|---:|
| smooth_lane_change | Current CV | 111.3/116.7/3076.5 | 100.0 | 0.00 |
| smooth_lane_change | Causal CTRV | 111.2/119.4/3084.9 | 100.0 | 0.00 |
| speed_weave | Current CV | 111.7/127.0/3090.8 | 92.2 | 0.00 |
| speed_weave | Causal CTRV | 111.9/140.1/3097.2 | 100.0 | 0.00 |

All four solves were run as concurrent offline jobs. Walltime includes machine contention and excludes wrapper overhead; it does not demonstrate real-time operation. Effective communication is delay0/drop0/pub1; prescribed computation latency0. Retained original cfg communication/info fields are overridden by the injected channels.
