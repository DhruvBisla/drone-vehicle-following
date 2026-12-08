# Setup verification — December 8, 2026

These checks concern the development environment and mathematical interfaces. They do not establish drone-following performance, physical validity, stability or recursive feasibility.

## Environment

Apple Silicon macOS; project-local Python 3.12.14. Locked versions include NumPy 2.5.5, MuJoCo 3.17.0, CasADi 3.8.2, Matplotlib 3.11.2, pytest 9.2.0 and ipykernel 7.4.0. See `uv.lock` for transitive dependencies. `sh setup.sh` was executed successfully with the lockfile and local Python installation.

## Completed checks

| Check | Outcome |
| --- | --- |
| Focused tests: snapshot isolation, frame rejection, integration consistency, projection orientation/depth, common-world translation, rejection of failed/nonfinite/constraint-violating solutions | 10 passed |
| `scripts/smoke_test.py --headless` | Passed |
| Current-state-only constant-velocity prediction | Passed numerical check |
| CasADi / IPOPT scalar constrained optimization | `Solve_Succeeded` |
| MuJoCo scene loading and 250 force-driven physics steps | Passed position/velocity checks |
| Analytic camera mount versus MuJoCo camera pose | Matched numerically |
| Pinned team notebook: one initial N=20 optimization solve | `Solve_Succeeded` |
| Checked adaptation: 18 s per information mode | 360 accepted solves, zero failures; archived at `results/baseline-20261208/` |
| Report using saved VS Code XeLaTeX task | Built 3 pages; visually inspected; no unresolved LaTeX warnings |
| VS Code JSON configuration | Parsed; task commands are explicitly tied to the project environment |

Generated metadata is stored in ignored `outputs/smoke_test.json` and `outputs/team_reference/single_solve_check.json`. Reproduce checks with commands in the README. The notebook checker reads the pinned team commit from Git, not a modified notebook.

## Graphics limitation

Offscreen rendering via `scripts/smoke_test.py --render` failed from this tool execution session with `invalid CoreGraphics connection`, including a run outside the filesystem sandbox. The macOS `mjpython` viewer attempt also exited abnormally (status 134). No rendered image or interactive viewer was visually verified. Physics stepping and numerical camera-pose checks are independent of this limitation and passed.

The next check is to run **Final project: MuJoCo viewer** from VS Code in the logged-in macOS desktop session, or `.venv/bin/mjpython scripts/view_scene.py --duration 10` from a local terminal. This is a pending validation step, not a guarantee that the desktop path works. Offscreen rendering can then be checked with `.venv/bin/python scripts/smoke_test.py --headless --render`.

## Not yet validated

- General closed-loop reliability across scenarios. The adapted runner completed one 18-second scenario per mode; see `docs/preliminary-results.md`.
- Retuned parameters or real-time guarantees. The modular adapter and checked execution are implemented.
- Quadrotor attitude/actuator dynamics and a low-level controller.
- Camera image size, occlusion and perception.
- VS Code UI interaction, notebook kernel selection and Obsidian Mermaid rendering in the actual apps.
- Public website deployment or final submission readiness.

No instructor reference material or existing homework LaTeX recipe was changed. Local Obsidian notes, environments, caches, notebook reference copies and generated PDF output are excluded from the repository commit.
