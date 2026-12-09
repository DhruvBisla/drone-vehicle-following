# Turning forecast diagnosis

Six new18s records; three frozen current-CV records reused. Post window12–18s. No weights or physical parameters changed.

| Shot | Forecast | Post bearing RMS [deg] | Post position RMS [m] | Bearing reduction vs CV [%] | FOV loss [%] | Area RMS | Min tilt/depth margin [deg/m] | Solve median/p95 [ms] |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| rear | Current CV | 12.3558 | 2.5781 | 0.00 | 0.00 | 0.0452 | 29.417/12.155 | 109.7/113.1 |
| rear | Oracle (noncausal) | 0.3412 | 0.1010 | 97.24 | 0.00 | 0.0201 | 14.579/12.055 | 111.0/148.5 |
| rear | Causal CTRV | 0.3412 | 0.1010 | 97.24 | 0.00 | 0.0208 | 13.805/12.041 | 109.2/145.8 |
| left | Current CV | 12.6039 | 2.6247 | 0.00 | 0.00 | 0.3986 | 28.353/11.777 | 110.8/116.6 |
| left | Oracle (noncausal) | 0.1867 | 0.0422 | 98.52 | 0.00 | 0.1904 | 13.092/12.065 | 111.0/115.7 |
| left | Causal CTRV | 0.1867 | 0.0422 | 98.52 | 0.00 | 0.1922 | 12.134/12.034 | 110.8/124.2 |
| right | Current CV | 12.8571 | 2.7555 | 0.00 | 0.00 | 0.0357 | 28.854/12.241 | 124.2/128.1 |
| right | Oracle (noncausal) | 0.4442 | 0.1584 | 96.55 | 0.00 | 0.2107 | 14.477/12.010 | 125.3/128.2 |
| right | Causal CTRV | 0.4442 | 0.1584 | 96.55 | 0.00 | 0.2100 | 13.704/12.008 | 125.0/137.8 |

FOV/area and margins cover the full18s, including initialization. Physical bounds are independently replayed every2ms; FOV and area use saved100ms camera samples and the unchanged common rear ellipsoid-area target. These are sampled diagnostics, not continuous safety or real-time guarantees.

| Forecast | Car2s endpoint RMS [m] | Excluding first zero-rate bootstrap [m] |
|---|---:|---:|
| Current CV | 1.7680446 | 1.7680446 |
| Oracle (noncausal) | 0 | 0 |
| Causal CTRV | 0.13178226 | 7.5891842e-15 |

Vehicle forecasts are identical across shots. The first causal forecast is CV because no previous heading has arrived. All subsequent estimates use received history only; the exact constant-turn route is favorable to CTRV.

Effective settings: CV and CTRV publish and receive every100ms, with zero loss, communication delay and computation delay. Oracle reads true future only as a diagnostic. The original config fields retained in protocol/summary are baseline provenance and are overridden by the injected channel; they do not indicate a delay/drop experiment.

Runtime is desktop solver walltime, including solver contention during parallel records. Nominal100ms exceedance is not a measured deployment deadline result; wrapper/propagation overhead is not included.

| Shot | Forecast | Full bearing RMS [deg] | Startup0–4s bearing RMS [deg] |
|---|---|---:|---:|
| rear | Current CV | 12.0573 | 10.9417 |
| rear | Oracle (noncausal) | 1.3475 | 2.7933 |
| rear | Causal CTRV | 1.5466 | 3.2263 |
| left | Current CV | 12.2991 | 11.1626 |
| left | Oracle (noncausal) | 1.3045 | 2.7522 |
| left | Causal CTRV | 1.5109 | 3.1943 |
| right | Current CV | 12.5364 | 11.3317 |
| right | Oracle (noncausal) | 1.4109 | 2.8827 |
| right | Causal CTRV | 1.6157 | 3.3339 |
