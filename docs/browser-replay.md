# Project page and 3D replay

The project page uses a compact research-paper structure: overview, method, experiments/results, and references. Overleaf and the intentionally blank Slides deck remain linked. The public site is hosted in the separate [website repository](https://github.com/YuC-0423/drone-vehicle-following-site); this update does not change presentation content or experimental results.

## Preview

From the repository root, run this in a desktop Terminal and keep it running:

```sh
python3 -m http.server 8765 --bind 127.0.0.1 --directory docs
```

Open <http://127.0.0.1:8765/>. Stop the server with Ctrl+C. It serves only the public `docs/` directory on the local machine.

The 3D figure supports orbit/zoom, playback, timeline scrubbing, a top view, prediction overlays, and a synchronized rigid-camera view. Playback starts paused. Result-table filters do not select the demonstration run: the figure names its one archived attitude-aware/current-state-CV/team-route run explicitly.

## Data and rendering

`scripts/export_browser_replay.py` exports the archived MuJoCo trajectory to `docs/assets/replay-data.json`. Run it with `.venv/bin/python`. It checks finite arrays, sample counts, normalized quaternions, timing, archived visibility/separation metrics, and exact float round trips. The JSON includes the source run and SHA-256.

The browser uses vendored Three.js 0.187.0 (MIT) to display 181 saved poses over 18 seconds. It holds the recorded 0.1-second samples; neither MPC nor physics is executed in the browser. Road and vehicle graphics are illustrative. The camera uses the archived full quaternion, 25-degree downward mount, and 70-by-45-degree FOV. The image aspect ratio is derived from those FOV angles. Visibility indicators use geometric point/box projection, not rendered-pixel detection or occlusion.

At initialization, the Three.js camera transform is checked against the archived reference-point image coordinates and depth for every sample. Maximum discrepancy in the current run: `2.66e-14`. This verifies projection conventions, not photorealism or physical accuracy. A static/GIF preview remains available if WebGL initialization fails.

## Verification on December 8, 2026

- Actual browser rendering checked at desktop and 390-pixel mobile widths; no page overflow or browser console errors/warnings observed.
- Playback advanced to the last sample; seeking, top/reset views, prediction toggle, and result filters worked. At 3.8 seconds the whole-box indicator correctly reported clipping.
- The user confirmed that `mjpython scripts/view_tracking_run.py ... --camera follow --speed 0.25` opens a native MuJoCo 3D window from the macOS desktop Terminal. The agent's command execution environment still returns `invalid CoreGraphics connection`; native screenshot/video export from that environment is not verified.
- No controller, optimizer weights, simulation trajectory, paper, or Slides content changed.

The publication mirror is `../final_project_site`. Its refresh script explicitly includes the replay data, JavaScript, CSS, Three.js files, and license. Refreshing the mirror does not publish it.


## Link-preview image

The HTML head declares a versioned 1200 × 630 JPEG through Open Graph and Twitter metadata. `assets/social-preview-3d-v1.jpg` shows the saved 8.0-second pose, rendered using the same scene and calibrated rigid camera as the interactive figure. It is a display of the archived experiment, not a new simulation. Messages link previews do not execute JavaScript, so they cannot capture the interactive figure automatically.

To reproduce the cover, serve `docs/` locally, open `social-preview.html`, select sample 80, and click **Export JPEG cover**. This local authoring page enables drawing-buffer preservation for export; ordinary website playback keeps it disabled. The authoring page is excluded from the public mirror's allowlist. Inspect the downloaded image before copying it into `docs/assets/`; use a new image filename when replacing a published cover. Existing messaging-app cards may retain cached previews.
