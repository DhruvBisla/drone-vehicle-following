# Recorded CV/CTRV comparison with execution delay

[Open the comparison](delay-demo.html). Serve this `docs/` directory with a local HTTP server; the page uses the existing vendored Three.js modules and does not require a backend or external CDN. This new page preserves the original homepage and replay.

A [single-file offline copy](assets/delay-demo/offline.html) is also exported (about 3.5 MB). It embeds the data, styles, and all four JavaScript modules via an import map, so the user can open it without starting a server. Its module dependency closure, embedded-data equality, and inline JavaScript syntax have been checked. The offline copy itself has not been opened through a browser-tool local-file workaround; its rendering check is separate from the HTTP-served page.

The default four recordings are from [`forecast-delay-20261208`](../results/forecast-delay-20261208/): two varying routes, each with current CV and causal CTRV, a fixed rear shot, and a prescribed 200 ms computation delay. Application-time state/forecast alignment and two-stage input blocking are active in both members of each pair. Exact vehicle messages arrive every 100 ms without communication delay or loss. These effective channel settings override the historical communication fields retained in the baseline configuration.

The synchronized viewer shows actual saved drone/car poses, the requested following position (green wire sphere and muted trail), the archived rigid-camera attitude, actual/requested bearing, eight-corner visibility, and the current held-input/pending-result interval. It does not render predicted future paths as actual motion. No optimization, `mj_step`, or physical interpolation runs in the browser: samples are held at their saved 100 ms timestamps. Scene meshes are compiled from the existing MuJoCo replay helper separately for each route; the scene XML files in `assets/delay-demo/` can be inspected independently. Decorations retain the physical fields of the base model, but this is a replay scene, not a new physics experiment.

## Export and checks

From the repository root:

```sh
.venv/bin/python scripts/export_delay_demo.py
```

The exporter requires a passing four-record independent audit before writing browser data. It verifies the base-model hash, finite/normalized archived poses, saved-record length, effective communication settings, geometry-derived visibility against reported metrics, the exact executed input associated with each applied decision, and two-stage equality of every saved control plan. JSON round trips preserve the numerical arrays exactly. It recomputes the ground-reference camera projection from saved quaternions independently of the browser. The JavaScript additionally checks that Three.js projection agrees with those archived image coordinates before enabling each view.

Current export: 724 saved states and 720 executed intervals across four records; maximum Python projection discrepancy is `3.20e-14`. [Export validation](assets/delay-demo/export-validation.json) records per-condition results. Three deliberate corruptions—quaternion, executed input, and within-block future command—were rejected, as recorded in [corruption checks](assets/delay-demo/corruption-checks.json). JavaScript syntax was checked using `node --check docs/delay-demo.js`. These checks do not substitute for browser rendering review.

Each source NPZ, summary, and decision log has its own SHA-256 in [comparison.json](assets/delay-demo/comparison.json). The protocol and independent audit hashes are also included. No absolute local paths or private messages are exported. The asset folder includes the per-route derived MJCF and its hash, as well as the base-model and shared-helper hashes.

## Time semantics

- Physical samples: `k × 0.1 s`, for `k = 0…180` in a completed recording.
- Solves submit at `k = 0, 2, …, 176`; accepted commands apply at `k = 2, 4, …, 178`.
- The first two intervals use hover. Later intervals use the archived `command_origin_decision` mapping and actual held input; there are 89 applied updates, not 180 distinct MPC plans.
- The label at a sample describes the command/pending result for the interval beginning at that sample. The terminal sample is labeled as the end of the recording.
- A partial recording stays at its final saved pose and is marked “Stopped” while the shared clock can continue for the other recording. Its RMS is explicitly a full-observed-record metric; unequal-duration RMS values should not be ranked as matched exposure.

The camera is rigidly mounted at 25° downward tilt and 70° × 45° FOV. Visibility is the archived geometric box test; it excludes occlusion and detectability. Prescribed delay and measured wall-clock solve runtime are different quantities. The page makes no claim of real-time execution, hardware validity, or formal safety.

## Browser review handoff

Main chat tested the HTTP-served page after the user restarted the local server: desktop rendering, route selection, playback, pause, seeking, and end-of-record state passed. Both routes' independent browser projection discrepancies were approximately `4–5e-14`; no console errors or warnings were observed. The 390 px mobile layout had no horizontal overflow. Main chat found the bearing chart's scaled labels too small on mobile, so the SVG now uses a viewport matching its CSS width with 13 px text, instead of shrinking a desktop viewBox. Lighting/tone mapping and the background were also adjusted for scene contrast; geometry and source RGBA are unchanged. Main chat reinspected both refinements: the mobile labels/legend are readable, and the scene remains usable with the new lighting. The inline offline version also initialized and passed projection checks when served over HTTP; direct file-scheme runtime was not separately tested.

`document.body.dataset.ready` becomes `true` only after both Three.js views and projection checks initialize. Each `.run` records `data-projection-error` and the currently displayed `data-sample-index`. No publication or original-homepage change was performed by this demo task.
