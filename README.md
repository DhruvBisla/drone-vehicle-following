# Drone Following of an On-Road Vehicle

ME C231A · Group 20 · Fall 2026

**Status: reproducible development setup on the `yucheng` branch.**

[Team repository](https://github.com/DhruvBisla/drone-vehicle-following) · [Existing team prototype and integration notes](docs/team-repository.md)

The `yankang` branch contains the original MPC notebook. This branch adapts its formulation into a runnable module, adds checked solver execution and reproducible comparison logs, and preserves the original notebook on its own branch.

The project studies how a drone can follow a moving car while maintaining a desired relative position and camera framing. The proposed controller uses acceleration and yaw-rate inputs. Start with a simplified model and ideal state sharing; add complexity only after the baseline is understood and verified.

## Start in VS Code

On this Mac, open the course workspace `.vscode/final-project.code-workspace` (one directory above this project). It reuses the existing course LaTeX settings and selects this project's Python environment. Python, Pylance, Jupyter and LaTeX Workshop are already installed.

From the **course-root terminal**:

```sh
cd final_project
sh setup.sh
.venv/bin/python -m pytest -q
.venv/bin/python scripts/smoke_test.py --headless
```

`setup.sh` uses the existing `uv` package manager, stores Python 3.12 in `.python/`, creates `.venv/`, and installs the exact dependencies in `uv.lock`. The directories are local and ignored by Git. Other machines need `uv` first; see <https://docs.astral.sh/uv/getting-started/installation/>. Rerun setup after moving the project because virtual environments are not portable.

The smoke test checks interfaces, geometry, the optimization solver and MuJoCo. It is **not a closed-loop tracking experiment**.

To run the actual numerical MPC comparison (choose a new output directory for each run):

```sh
.venv/bin/python scripts/run_comparison.py --output outputs/my-comparison
```

This runs the original team model with current-state CV prediction and perfect future lookahead. Failed or constraint-violating solves stop that run; no unchecked debug iterate is applied. [Preliminary results and limitations](docs/preliminary-results.md) document the first successful 18-second comparison.

For a fresh Git clone, open the repository folder directly in VS Code, select `.venv/bin/python`, and run the commands above from the repository root without `cd final_project`. The course-specific workspace/tasks described here live outside the repository on the current Mac. Notebook support is provided by ipykernel; the report also has standalone build instructions in `paper/README.md`.

For the macOS interactive scene:

```sh
.venv/bin/mjpython scripts/view_scene.py
```

The physics/headless checks passed. Rendering from the agent tool session failed with `invalid CoreGraphics connection`; graphical startup still needs checking in the logged-in desktop session. See [verification details](docs/setup-verification.md).

Use `mjpython` for the macOS passive viewer. The viewer shows the setup scene, not a completed drone-following controller. See the [MuJoCo Python guide](https://mujoco.readthedocs.io/en/stable/python.html).

In VS Code, **Terminal → Run Task → Final project: …** provides setup, tests, smoke test, viewer and paper build. **Run and Debug → Final project: headless smoke test** uses the exact project interpreter. The graphical viewer is launched as a task, not through the ordinary Python debugger.

## What each component is

| Component | Type | Role |
| --- | --- | --- |
| VS Code | Editor | Write/debug Python, edit LaTeX, preview PDFs |
| Python + `.venv` | Runtime + isolated environment | Execute project code with reproducible dependencies |
| V2V | Information-sharing interface | Timestamped car-state messages; currently simulated in process |
| NumPy | Python package | Vectors, frames and dynamics |
| CasADi + IPOPT | Optimization framework + solver backend | Build and solve the future nonlinear MPC problem |
| MuJoCo | Physics/rendering package | Plant experiments and mounted-camera visualization |
| Matplotlib | Python package | Reproducible scientific figures |
| pytest | Development package | Check mathematical and interface contracts |
| Obsidian | English project record | Reasoning, assumptions, questions, decisions and progress |
| MacTeX / LaTeX Workshop | Document toolchain | Editable research-style course report |
| Git / GitHub Pages | Versioning / eventual hosting | Code history and a future public research page |

V2V is not a package to install. We implement its message contract. No radio protocol, ROS, vehicle hardware or image detector is required for this baseline. A current-state message does not give the controller access to the simulator's future trajectory.

## System architecture

```mermaid
flowchart TD
    CAR[Car scenario / simulated ground truth] -->|Current state only| V2V[Ideal V2V interface]
    V2V --> PRED[Car prediction]
    PRED --> REF[Following reference]
    REF --> MPC[MPC formulation + CasADi / IPOPT]
    PRED --> MPC
    CAM[Camera projection inside the prediction model] --- MPC
    MPC -->|First acceleration and yaw-rate input| PLANT[Drone plant]
    PLANT -->|Drone current state| MPC
    CAR --> LOG[Experiment logging]
    PLANT --> LOG
    LOG --> FIG[Figures / paper / eventual project page]
```

The numerical MPC closed loop is now implemented using the team formulation. MuJoCo remains a separate setup scene; the controller has not yet been connected to a detailed quadrotor plant. A MuJoCo rigid-body model would need a suitable input adapter or low-level flight controller to execute high-level acceleration/yaw-rate commands.

## Project layout

```text
configs/                 Illustrative baseline parameters
src/drone_following/      State, V2V, prediction, dynamics and camera interfaces
models/                  MuJoCo scene definition
scripts/                 Environment and scene verification
tests/                   Geometry and information-boundary checks
docs/                    Architecture, experiments and publication planning
outputs/                 Generated local evidence; not committed by default
paper/                   Editable report sources and build/ output
pyproject.toml + uv.lock  Dependency declaration and resolved versions
```

The checked-in initial [comparison results](docs/preliminary-results.md) include plots and a reproducible run manifest.

The English narrative record is in Obsidian:
`2-Cal/Fall 2026/ME C231A/Final Project/Final Project.md`.
The engineering instructions live here so a future repository can be used without the private vault. Do not copy private messages or vault contents into a public repository.

## Work in learning order

1. Review frame conventions, state definitions and the reference offset.
2. Derive the discrete drone model and car predictor.
3. Check camera geometry and choose desired framing.
4. Review the existing team notebook, derive its formulation, and integrate the agreed MPC objective and constraints.
5. Run tracking scenarios and record failure cases as well as successes.
6. Compare current-state sharing and planned-trajectory sharing fairly.
7. Decide whether more detailed MuJoCo dynamics add useful evidence.
8. Complete the course report/video and then the GitHub project page.

To inspect the pinned team notebook in this environment, run `.venv/bin/python tools/check_team_notebook.py` after `git fetch origin yankang`. It saves a local reference copy and checks one initial optimization solve. Select this project’s `.venv/bin/python` as the VS Code notebook kernel.

See [experiment plan](docs/experiment-plan.md), [architecture](docs/architecture.md), and [publication plan](docs/publication-plan.md). Runtime checks are recorded in [setup verification](docs/setup-verification.md).

## Report and final deliverables

Use a CoRL-inspired scientific structure, while honoring the actual course deliverables: a **3–5 page technical report**, a **5-minute YouTube presentation linked in the abstract**, and a **separate individual peer/self evaluation**. The supplied course screenshot lists **December 15, 2026, 11:59 PM** for both final submissions; it does not explicitly label the timezone.

This is a course project, not a CoRL submission. The draft must not imply experimental success, stability or recursive-feasibility guarantees without evidence. The eventual public site should link the finished paper, video and reproducible code, and clearly separate demonstrations from validated results.
