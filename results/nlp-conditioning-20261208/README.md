# Five stopped NLPs: exact capture and isolated scale experiment

See [the diagnostic report](../../docs/nlp-conditioning-and-saturation.md). These are the five remaining team-route failures of `cold-restart-matrix-20261208`, whose complete 18-condition result is 13/18.

Each `framing*/summary.json` identifies controller, mode, exact step and captures. `failure-XX/nlp.casadi` stores the exact parameterized objective, constraints and bounds; `iterate.npz` stores initialization, rejected iterate, multipliers and derivative data. `diagnosis.json` includes full solver history, raw stationarity, primal residual, Jacobian scales/rank and saturation diagnostics. The observation-only closed-loop reruns are bitwise identical to the prior archives. The final cold-retry captures are the five matched frozen problems.

Each `scaling-framing*/summary.json` compares original automatic scaling with fixed positive objective scaling 0.1, using the same exact NLP and initial point. Automatic replay reproduces all five original final iterates exactly. Fixed scaling accepts zero of five. No candidate solution is executed, no constraint is relaxed, and the negative result is retained.

`scaling-diagnosis.json` distinguishes initial objective gradient, automatic scale estimates, final scaled dual history and raw stationarity. The active-Jacobian singular-value diagnostic is not the full KKT condition number. Solver failure is not a global infeasibility proof.

The follow-up smoothing candidate is separate, under `../smooth-saturation-20261208/`; it does not combine fixed objective scaling with the approximation. `source_snapshot` retains the hard-predictor source used for capture.
