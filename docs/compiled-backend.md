# Optional exact compiled derivatives

The stable clean-checkout entry is `scripts/run_set_based.py`; it uses the original exact CasADi derivatives and never compiles implicitly. Compilation is an optional research backend, not a model simplification. The evaluated candidate keeps expanded objective/constraint functions (`expand=True`) and substitutes compiled exact gradient, constraint Jacobian and Lagrangian Hessian callbacks. The IPOPT option is **`hess_lag`**, bound to the generated function **`nlp_hess_l`**. The archived initial `hess_l` option was an API error and must not be copied.

Both objectives were verified at 16 frozen derivative points and 28 candidate solves. Four complete closed-loop regressions then matched original states/inputs to roundoff and passed independent physics/constraint audit. Warm pipeline medians were approximately 93–99 ms, but two warm lane/region calls and all first calls exceeded 200 ms. This is an implementation improvement on tested problems, not a general real-time guarantee. See `results/shared-jit-profile-20261209/README.md` and `results/compiled-set-delay-20261209/README.md` when those evidence archives are present.

## Explicit build and research reproduction

This path requires the **complete local** frozen `results/runtime-profile-20261209` archive (including each `entered-0.npz` and `solution.npz`) and all original study/source files referenced by its protocol. It is not archive-free. Compact public evidence may omit these inputs and generated native artifacts; the stable default command still runs without them. A `.dylib` built on this Mac is not a portable dependency.

Use a new output directory. Run these sequentially. Each explicit compile can take many minutes and consumes substantial memory; there is no implicit retry, fixed timeout or change to precision. The two successful reference compilations took approximately 530 s and 932 s, excluding earlier interrupted attempts.

```sh
.venv/bin/python tools/benchmark_shared_jit.py --output results/shared-jit-reproduction --phase prepare
.venv/bin/python tools/reproduce_shared_backend.py --output results/shared-jit-reproduction --mode region --phase graph
.venv/bin/python tools/reproduce_shared_backend.py --output results/shared-jit-reproduction --mode region --phase compile-validate
.venv/bin/python tools/reproduce_shared_backend.py --output results/shared-jit-reproduction --mode region_area --phase graph
.venv/bin/python tools/reproduce_shared_backend.py --output results/shared-jit-reproduction --mode region_area --phase compile-validate
.venv/bin/python tools/shared_jit_backend.py --output results/shared-jit-reproduction --phase benchmark
.venv/bin/python tools/summarize_shared_jit.py --output results/shared-jit-reproduction
```

The explicit builder preserves shared MX function calls while generating the actual IPOPT derivative callbacks; it does not expand the full horizon into a giant SX C function. It writes the actual command and monotonic elapsed time. On this Mac the compiler command is:

```sh
/usr/bin/clang -O3 -fno-fast-math -ffp-contract=off -fPIC -shared callbacks.c -o callbacks.dylib
```

The flags, exact Hessian, model integration, horizon, constraints, weights, solver options and acceptance tolerances match the validated candidate. No fast-math is enabled. `compile-validate` checks eight x0/accepted points for that objective through the actual solver's External functions before the benchmark can proceed. Diagnostic Hessian multipliers and predeclared tolerances are recorded in the protocol. The generation-only reproduction check is separate from compilation: the current delivery does not repeat the two expensive successful compilations.

The benchmark adapter deliberately uses `shared_jit_backend.attach`, not the historical rejected binding in `benchmark_shared_jit.attach`. The final closed-loop runner also imports the corrected adapter. Cache reuse, configuration probe, first optimizer call and warm solves are timed separately. `Opti.to_function` constructs an unused configuration-probe solver; it does not prewarm the actual first `Opti.solve`.

## Scope of evidence

The frozen-problem comparison is the proper paired speed measurement. Historical full-episode baseline times came from two concurrent workers and are not a fair serial speed-ratio denominator. The new full episodes test closed-loop behavior and expose slower cases omitted by the eight selected frozen problems. All execution remains prescribed 200 ms alignment/blocking; the plant's simulated scheduling does not follow desktop elapsed time. Original physical clipping, 13-state predictor, exact AD and causal information boundaries are unchanged.
