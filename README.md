# Camera-aware drone following with MPC

**ME C231A · UC Berkeley · Group 20**

Dhruv Bisla · Yucheng Yang · Yankang Liu

A drone follows a moving car using MPC, timestamped V2V messages, and a rigidly mounted camera. We compare the preserved team controller with two new controllers, isolating the effect of attitude prediction in a MuJoCo rigid-body simulation.

![Recorded drone motion and camera geometry](docs/assets/tracking-preview.gif)

*Recorded numerical trajectories and geometric camera projection; not a flight experiment or rendered sensor image.*

## Current results

36 trials across two routes: 28 complete and eight original-baseline rigid-body runs stopped early. On the team route with current-state sharing, attitude prediction reduced target-point out-of-view samples from **9.9% to 0%**, while standoff RMSE increased from **0.64 m to 1.43 m**. Whole-car clipping and soft separation violations remain unresolved; no hardware or stability guarantee is claimed.

[Results and limitations](docs/tracking-results.md) · [Model and literature](docs/literature-and-controller-design.md) · [Project page source](docs/index.html)

## Quick start

Install [uv](https://docs.astral.sh/uv/getting-started/installation/), then run from the repository root:

```sh
sh setup.sh
.venv/bin/python -m pytest -q
.venv/bin/python scripts/run_tracking_experiment.py --output outputs/my-study
```

Use a fresh output directory. Exit code `2` means at least one recorded condition stopped; other conditions still run.

[Development / VS Code](docs/development.md) · [Verification and replay](docs/setup-verification.md) · [GitHub Pages setup](docs/github-pages.md)

The [public project page](https://yuc-0423.github.io/drone-vehicle-following-site/) is hosted separately; `docs/` contains its concise paper-style layout and interactive 3D replay. See [preview instructions](docs/browser-replay.md). Paper and presentation content remain paused. Next: whole-car framing and delayed-information constraint violations. Yankang’s original notebook remains on the [yankang branch](https://github.com/DhruvBisla/drone-vehicle-following/tree/yankang).
