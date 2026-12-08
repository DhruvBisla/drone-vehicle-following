# Team repository and existing prototype

Repository: [DhruvBisla/drone-vehicle-following](https://github.com/DhruvBisla/drone-vehicle-following).

The user designated **`yucheng`** as the destination for this setup. `main` and the other team branches are not modified. At inspection on December 8, 2026:

| Branch | Inspected commit | Contents |
| --- | --- | --- |
| main, dhruv, yucheng (before setup) | `b9cea38357b2c3087d583a4562d8934d50552c65` | Initial README |
| yankang | `a9993ae88004c794e77ce2ea2a60341e9f5fad78` | README and an MPC notebook |

The existing [Yankang notebook](https://github.com/DhruvBisla/drone-vehicle-following/blob/a9993ae88004c794e77ce2ea2a60341e9f5fad78/MEC231A_Final_Project_droneMPC_F26.ipynb) implements a CasADi nonlinear MPC with the same seven-state/four-input double-integrator model, camera centering, standoff/heading/velocity penalties, soft distance/FoV/depth constraints and a closed-loop comparison driver. It is a team prototype, not newly authored in this setup.

The local `team_mpc.py` now adapts the existing formulation with attribution and unchanged weights. `MPCController` adds checked execution; the comparison runner separates current-state CV from perfect lookahead. The original notebook remains unchanged on `yankang`. The next step is to understand this formulation and resolve its modeling limitations, rather than maintaining two unrelated controllers.

## Compatibility check

```sh
git fetch origin yankang
.venv/bin/python tools/check_team_notebook.py
```

The checker reads the pinned notebook revision, stores an unmodified reference copy in ignored `outputs/team_reference/`, executes only reviewed definition cells, and solves one initial N=20 optimization problem. It does not run the installation magic, the complete benchmark or plotting cells. The reference can be opened in VS Code; select `.venv/bin/python` as the notebook kernel (ipykernel is included).

One initial solve succeeded in this environment. A subsequent checked 18-second closed-loop run in each mode also completed; see `docs/preliminary-results.md`. This is single-scenario numerical evidence, not a general reliability or theory claim. See `docs/setup-verification.md` for evidence.

## Important interpretation points for follow-up

- The notebook's `predict_v2v` slices the actual future scenario arrays. Interpret this as ideal/perfect trajectory lookahead. It differs from current-state sharing and from an imperfect communicated plan.
- Large slack penalties alone do not establish zero slack whenever an unsoftened problem is feasible. Soft constraints do not preserve a hard collision-avoidance guarantee. Any recursive-feasibility statement needs explicit assumptions and proof.
- A scaled terminal tracking cost does not by itself establish stability.
- The original notebook applies the solver’s debug iterate after a `RuntimeError`. The new wrapper instead rejects failed/nonfinite/constraint-violating solutions and terminates that simulation run without applying an action.
- The notebook and setup scene have different illustrative camera/geometry parameters. Their shared state dimensions do not mean the configurations are already interchangeable.

These are integration questions based on source inspection, not a completed code review or instructions to rewrite a teammate's branch.
