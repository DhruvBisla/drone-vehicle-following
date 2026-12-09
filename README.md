# Camera-aware drone following with MPC

**ME C231A · UC Berkeley · Group 20**  
Dhruv Bisla · Yucheng Yang · Yankang Liu

A rigid-camera drone follows a moving car using nonlinear MPC and timestamped vehicle messages. A 13-state predictor models attitude response; a separate force/torque-driven MuJoCo plant evaluates the motion. The final study compares a fixed following point with a preferred following region, with and without an image-area objective.

## Main findings

- Allowing position choice inside a preferred region reduces image-center error and command variation on the two tested routes, at the cost of image-size accuracy.
- Adding image-area cost improves the lane-change case but slightly worsens several metrics on the weave route. There is no universal winning objective.
- All six matched objective runs and four prescribed 200 ms execution-delay runs finish 18 s with zero sampled whole-car FOV loss. Some preferred-region excursions remain; that region is soft.

These are finite, offline simulations with illustrative physical parameters. There is no hardware validation, real-time guarantee, or proof of recursive feasibility/stability.

[Actual state, cost and constraints](docs/implemented-formulation.md) · [Set-objective comparison](results/set-objective-20261209/README.md) · [200 ms study](results/set-delay-20261209/README.md) · [Supporting forecast experiments](docs/forecast-transfer-study.md) · [Literature](docs/literature-and-controller-design.md)

## Run locally

From this directory:

```sh
sh setup.sh
.venv/bin/python -m pytest -q
```

Current set-based tracking, without historical result archives or a compiled-library dependency:

```sh
.venv/bin/python scripts/run_set_based.py --objective region_area --route speed_weave --delay-ms 200
```

[Set-based configuration and code entry](docs/run-set-based.md). Use `--delay-ms 0` for zero prescribed computation waiting; neither setting is a real-time guarantee.

[Mac MuJoCo viewer](docs/run-mujoco-on-mac.md) · [VS Code setup](docs/development.md) · [Recorded 3D replay](docs/browser-replay.md)

For a study, use the reproduction command in its report and a **fresh output directory**. Keep existing archives unchanged. A reported early stop is part of the evidence, not an output to discard.

## Project materials

[Project website](https://yuc-0423.github.io/drone-vehicle-following-site/) · [Overleaf](https://www.overleaf.com/project/6b187b8087bd32410a582982) · [Shared Slides](https://docs.google.com/presentation/d/1VTTqR0EXazS3EvU7g2CmE3vwJXC13ULKCXXcRMNnNPQ/edit)

The website and its [recorded comparison demo](docs/delay-demo.html) show the earlier fixed-shot/forecast study. Overleaf is the collaborative report. The presentation recording and its YouTube link are still required. See [evidence and reproduction scope](results/README.md) for the published archives. Yankang’s original notebook remains on the [yankang branch](https://github.com/DhruvBisla/drone-vehicle-following/tree/yankang).
