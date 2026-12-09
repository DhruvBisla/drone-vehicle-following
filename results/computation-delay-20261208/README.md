# Prescribed computation latency with continued physics

**2/8 complete**: both zero-delay references finish, and all six positive-delay conditions stop. Every planned record is retained, including failures. The controller/plant/cost/constraints are frozen from the accurate smoothed 13-state baseline.

| Total latency | Current-CV duration | Delayed-CV duration |
|---|---:|---:|
| 0 ms | 18.0 s | 18.0 s |
| 100 ms | 12.5 s | 17.2 s |
| 200 ms | 12.2 s | 16.0 s |
| 300 ms | 6.6 s | 6.3 s |

[Frozen protocol and timing semantics](protocol.json) · [Full metrics](comparison.md) · [Figure](comparison.png) · [Audit](audit.json) · [Validation](validation.json) · [Interpretation and next intervention](../../docs/generalization-and-delay.md)

One solver job is in flight. Physics continues in 2 ms steps under the old command until the result arrives, then that result is applied and the next job may start. Communication continues at every 100 ms boundary. Initial hold is zero net acceleration/yaw rate. Latency is prescribed and includes any cold retry; actual desktop solve time is metadata only. No future feedback, latency compensation or overlapping jobs are used. At 200/300 ms, the one-job policy also reduces update frequency. A failed result terminates the record at its scheduled availability time, after the plant has continued during the delay. No rejected input is applied.

Both zero-delay runs match **all 20 original arrays bitwise**. The 40,983 audit checks pass, including held-input provenance, submission/ready/application timing, causal messages, observation age, predicted constraints, independent camera geometry and fresh MuJoCo reintegration. All 1,068 physical control intervals and 53,400 physics steps are replayed; maximum discrepancy is 5.55e-17. Actual actuator limits remain enforced with zero contacts.

The delayed-CV/200 ms run reaches 38.6731 degrees of actual roll/pitch and −0.3035 m of actual car-center optical depth. These violate the 35-degree and 1 m predicted-state bounds; they are preserved separately from the accepted NLP constraints. All eight observed records retain nonnegative altitude/speed margins. Five final solver statuses are `Maximum_Iterations_Exceeded`; current-CV/200 ms reports `Infeasible_Problem_Detected`. No global infeasibility proof follows from those statuses.

`trajectory.npz` stores physical states/held inputs per physical interval; predictions are indexed by accepted decision using `solve_steps` and `apply_steps`. These counts differ when commands are held. `decisions.json` includes accepted and final rejected attempts, frozen feedback and event times. `communication.json` includes every poll, including the stop boundary. `physics-audit.npz` stores the fresh 2 ms replay. No prediction tail is presented as executed motion.

`source_snapshot` and protocol hashes retain the frozen experiment. `analysis_snapshot` and `analysis-manifest.json` retain final audit/summary/test sources. The corresponding 253-test log is in `../generalization-20261208/tests.log`; timing tests include early-application, future-feedback, incorrect-hold and observation-age corruptions. Negative results are the uncompensated reference for the next application-time prediction and update-period ablations. These are numerical latency-sensitivity experiments, not hardware or hard real-time validation.
