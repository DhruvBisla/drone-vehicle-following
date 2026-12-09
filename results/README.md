# Evidence and reproduction scope

The final course study is [set-objective-20261209](set-objective-20261209/README.md) (six matched fixed/region/region+area cases), followed by [set-delay-20261209](set-delay-20261209/README.md) (four prescribed 200 ms cases). Their published records include trajectories, decisions, communication, complete cost/constraint audits, configurations, and source snapshots. Earlier fixed-shot, pattern, forecast, and feasibility studies answer supporting questions; their results must not be mixed into the final matched objective comparison.

Use [the standalone runner](../docs/run-set-based.md) to run the final uncompiled controller from a fresh checkout. It needs no historical archive. The [implemented formulation](../docs/implemented-formulation.md) is the concise guide to the final state, objective, and bounds.

Earlier study folders retain summaries, protocols, figures, and source snapshots in Git. Their complete local raw archives are retained separately; most historical `run_* --prepare` and audit tools deliberately verify those prior archives and are **not** standalone fresh-clone entry points. A missing prior-archive file should not be worked around by disabling provenance checks. The regression fixture in `cold-restart-matrix-20261208/source_snapshot` is included for the test suite.

Runtime evidence is separate: [serial profile](runtime-profile-20261209/README.md), [compiled exact-derivative benchmark](shared-jit-profile-20261209/README.md), and the compiled closed-loop regression in `compiled-set-delay-20261209`. Generated C, compiler build directories, and native libraries are local build products, not portable repository dependencies. Compilation, first optimizer calls, and warm runtime are reported separately. Prescribed computation waiting is not an enforced hardware deadline.

Failed and interrupted experiments are retained in their reports. Compilation interruptions and administrative limits are not evidence that the control method is infeasible. Simulation uses illustrative physical parameters; sampled bounds and replay agreement do not establish hardware validity, universal safety, or recursive feasibility.
