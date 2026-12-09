# Final numerical handoff — 2026-12-09

Numerical source is frozen. No more experiments or tuning are pending. Main chat owns scoped team-repository push and Overleaf integration; this chat has not pushed.

## Stable runnable entry

```sh
sh setup.sh
.venv/bin/python scripts/run_set_based.py --objective region_area --route speed_weave --delay-ms 200
```

Original exact-derivative default,18s,idealcausalCTRV,13states,softpreferred/outer,actualhardplant. Requires uv;setup installsPython3.12 andlockededitablecheckout. Existingdependencies were used for verification;fresh dependencyinstallation was nottested. Four minimal-source0.6s smokes cover region/area x0/200ms with no results/generatedC/nativecache. Paths resolve fromcheckout. Noimplicitcompilation.

## Final evidence

- Core6: results/set-objective-20261209; delayedset4: results/set-delay-20261209. These are the report main evidence.
- Runtime profile: results/runtime-profile-20261209; sharedexactderivative benchmark: results/shared-jit-profile-20261209.16derivativepoints,28candidate+4sentinel,2.16–2.26x perproblemwarm speedup. Sentinel firstcalls are not warmcomparators.
- Finalbackendclosedloops: results/compiled-set-delay-20261209:4/4,356acceptedplans,65032auditchecks,36000freshphysicssteps;367pytesttests passed204.49s.
- Physicalstate/input agreement to roundoff. Lane/regionpreferredslack5.609e-5m andobjective2.486e-6 stoppingdifference retained.
- Pipeline warmmedians93.47–99.27ms,352warms total:2>200ms;fourfirstuses366–393ms>200ms. Largestwarm406.05ms,59iterations. No deadlineguarantee.
- reports/plots: this README.md/comparison.json/runtime.png/pdf/audit.json/validation.json. Minimal source smoke evidence: results/standalone-entry-20261209/validation.json.

## Code delivered in this last runtime/packaging phase


- `scripts/run_set_based.py`
- `scripts/run_compiled_set_delay.py`
- `configs/set_based_tracking.json`
- `docs/run-set-based.md`
- `docs/compiled-backend.md`
- `tools/check_set_based_entry.py`
- `tools/recover_standalone_smokes.py`
- `tools/reproduce_shared_backend.py`
- `tools/analyze_compiled_set_delay.py`
- `tools/summarize_shared_jit.py`

Existing corrected runtimeadapter tools/shared_jit_backend.py is used by both candidatebenchmark andclosedlooprunner. Librarygeneratedgrad/Jac/Hess remainExternal;f/g originalexpanded. Nativeartifacts/code areexcludedfrompublicsource;complete local archives are required for research reproduction. Explicitcorrectbuildcommands: docs/compiled-backend.md. Newgeneration-onlybuilder produces byteidenticalC/header forbothobjectives;no newcompilationneeded.

## Mathematics handoff

Mainchat docs/implemented-formulation.md reviewed read-only againstactualsource: stateorder13,input4,terminal3L_N (not4),relativevelocityrotation,guardedarea/localJacobian,preferred/common/outerslackseparation,hardpredictedlimits,softgeometry,ground-originseparation and200msschedule agree. No scientificsource changes requested.

## Scope for release

Include stable src/scripts/configs/tests/tools/dependencylock and effective config. Keep required testfixture results/cold-restart-20261208/source_snapshot/src/drone_following/inner_loop_model.py. Preserve compact core/delay/backend evidence with protocols/audits/decisions/trajectories/source snapshots/plots; old largeC/nativebuild products are not portable runtime dependencies. Fullhistoricalreproduction requires the referenced fullarchives; do not label allresearchscripts cleancheckout-ready.

Repository status inventory is code-status.txt; it also includes mainchat-ownedfiles and mustnotbe stagedblindly. No viewer/site/paper/Slides modified by thisnumericalphase. README.md line3 existingintentionalMarkdownhardbreak triggers gitdiffcheck whitespace; numericalsource diffcheck has no issue.
