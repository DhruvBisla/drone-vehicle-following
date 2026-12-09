# Following-pattern study

10/10 complete; 127,490 audit checks pass.

| Route | Shot | Duration [s] | Bearing RMS full/post [deg] | Position RMS full/post [m] | Whole-box FOV loss [%] | Common-target area RMS | Actual min tilt/depth margin [deg/m] |
|---|---|---:|---:|---:|---:|---:|---:|
| straight | rear | 18.0 | 0.000/0.000 | 0.000/0.000 | 0.00 | 0.000 | 35.000/12.241 |
| straight | left | 18.0 | 0.000/0.000 | 0.000/0.000 | 0.00 | 0.178 | 35.000/12.241 |
| straight | right | 18.0 | 0.000/0.000 | 0.000/0.000 | 0.00 | 0.178 | 35.000/12.241 |
| straight | step | 18.0 | 2.736/0.000 | 0.573/0.000 | 0.00 | 0.146 | 16.711/11.890 |
| straight | smooth | 18.0 | 0.137/0.051 | 0.034/0.012 | 0.00 | 0.118 | 29.615/12.191 |
| constant_radius_turn | rear | 18.0 | 12.057/12.356 | 2.516/2.578 | 0.00 | 0.045 | 29.417/12.155 |
| constant_radius_turn | left | 18.0 | 12.299/12.604 | 2.561/2.625 | 0.00 | 0.399 | 28.353/11.777 |
| constant_radius_turn | right | 18.0 | 12.536/12.857 | 2.684/2.755 | 0.00 | 0.036 | 28.854/12.241 |
| constant_radius_turn | step | 18.0 | 12.515/12.604 | 2.606/2.625 | 0.00 | 0.333 | 11.601/11.744 |
| constant_radius_turn | smooth | 18.0 | 12.155/12.614 | 2.533/2.627 | 0.00 | 0.279 | 24.770/11.779 |

Steady initial poses differ by mode; turning starts with car velocity,zero body rate and level look-at, not a perfect turning equilibrium. Post window is12–18s. Area uses the same rear-view physical ellipsoid reference for every shot; it is not a measured silhouette.

| Route | Shot | Window | Bearing RMS [deg] | Position RMS [m] | Acceleration-command change RMS [m/s³] | Yaw-command change RMS [rad/s²] | FOV loss [%] |
|---|---|---|---:|---:|---:|---:|---:|
| straight | step | preview | 5.559 | 1.164 | 4.689 | 0.401 | 0.000 |
| straight | step | transition | 3.505 | 0.733 | 1.701 | 0.191 | 0.000 |
| straight | step | post | 0.000 | 0.000 | 0.001 | 0.000 | 0.000 |
| straight | smooth | preview | 0.008 | 0.002 | 0.259 | 0.011 | 0.000 |
| straight | smooth | transition | 0.232 | 0.057 | 0.615 | 0.076 | 0.000 |
| straight | smooth | post | 0.051 | 0.012 | 0.120 | 0.006 | 0.000 |
| constant_radius_turn | step | preview | 16.500 | 3.412 | 4.869 | 0.404 | 0.000 |
| constant_radius_turn | step | transition | 11.851 | 2.475 | 1.884 | 0.223 | 0.000 |
| constant_radius_turn | step | post | 12.604 | 2.625 | 0.145 | 0.000 | 0.000 |
| constant_radius_turn | smooth | preview | 12.349 | 2.577 | 0.391 | 0.010 | 0.000 |
| constant_radius_turn | smooth | transition | 12.382 | 2.579 | 0.717 | 0.077 | 0.000 |
| constant_radius_turn | smooth | post | 12.614 | 2.627 | 0.169 | 0.005 | 0.000 |

Input-change statistics use commanded acceleration/yaw rate, not estimated physical jerk. Delta includes the previous actually applied command at window boundaries. Preview means4–6s; transition6–12s. Step feedforward is finite transport, with no differentiated position impulse. Zero prescribed computation delay remains an offline timing assumption.
