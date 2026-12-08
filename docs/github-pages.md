# Project page

The academic project page is a buildless HTML/CSS/JavaScript site in `docs/`. It has no backend, API key, tracking service, external font, or framework dependency. Its structure follows the centered academic title/authors, resource buttons, prominent demonstration, and readable technical sections of the user-supplied [Getting Over It project](https://khoaang.github.io/GettingOverIt/). Its public HTML source was inspected; a rendered visual match was not verified.

The files are prepared for GitHub Pages. **Creating these files does not enable Pages or deploy the site.** No Pages setting has been changed by this preparation.

## Local preview

From the repository root:

```sh
python3 -m http.server 8000 --directory docs --bind 127.0.0.1
```

Open `http://127.0.0.1:8000/` in a browser. Use HTTP rather than double-clicking `index.html`, because browsers restrict the result-data fetch on `file://` pages. Stop the server with `Ctrl+C`.

## Assets and result contract

The page expects these independently generated artifacts:

| Path under `docs/` | Role |
|---|---|
| `assets/project-results.json` | Recorded metrics, provenance, and available resource URLs |
| `assets/tracking-preview.gif` | Animation of saved numerical trajectories |
| `assets/tracking-preview.png` | Still preview for reduced motion and animation pause |
| `assets/controller-comparison.png` | Scientific comparison figure |
| `assets/controller-comparison.pdf` | Optional vector figure |
| `assets/paper.pdf` | Optional paper PDF; expose only when the included draft is reviewed |

`project-results.json` uses this schema:

```json
{
  "schema_version": 1,
  "updated_at": "2026-12-08",
  "revision": "source commit or snapshot identifier",
  "paper_url": null,
  "video_url": null,
  "results": [],
  "timeline": [
    {"date": "2026-12-08", "title": "Recorded milestone", "detail": "Evidence-backed description."}
  ]
}
```

Each result retains the experiment's existing metric names:

- `route` (or `scenario`), `controller`, `information_mode`, and `plant` identify the conditions. Optional `route_label`, `controller_label`, and `information_mode_label` customize readable labels.
- `completed`, `requested_steps`, `executed_steps`, and `evaluated_duration_s` identify complete and stopped runs.
- `standoff_rmse_m`, `out_of_physical_fov_fraction`, `car_box_out_of_physical_fov_fraction`, `distance_violation_fraction`, and `solve_ms_p95` are displayed. Missing/nonfinite metrics appear as an em dash, never as zero. Additional stored metrics are accepted. The current separation target is 4 m; if that configured target changes, update the table label and note as well.
- Known controller IDs are `team_baseline`, `camera_tracking_no_attitude`, and `camera_tracking`. Known information modes are `current_state_cv`, `delayed_state_cv`, `shared_ctrv`, and `perfect_lookahead`.

The interactive table displays only `mujoco_rigid_body` rows. Its default view selects the team route, all controllers, and current-state CV; users can change all three filters. Stopped runs have explicit status, executed duration, and partial-metric marks. The page does not rank partial and complete runs by error, infer unrecorded results, or claim hardware/theory validation.

Keep `paper_url` and `video_url` null until the corresponding deliverables are available. Relative same-origin resource URLs are checked before enabling their buttons; the paper can then use `"assets/paper.pdf"`. The presentation URL may be an explicitly reviewed HTTPS link. JSON strings are inserted with `textContent`, not HTML.

## Optional GitHub Pages publication

Only perform this after the project content is ready to publish and the repository owner/maintainer agrees to the publishing source. Repository admin or maintainer permission is required to configure Pages; ordinary push access need not include it.

1. Push the prepared files and assets to the repository's `yucheng` branch.
2. Open the repository's **Settings → Pages**.
3. Under **Build and deployment**, choose **Deploy from a branch**.
4. Select **yucheng** and **/docs**, then save.
5. Check the resulting Pages workflow and the URL reported by GitHub. Do not describe the site as published until that deployment succeeds.

With the current owner and repository name, the expected project URL would be `https://DhruvBisla.github.io/drone-vehicle-following/`; this is a prospective address, not a verified deployment. The `.nojekyll` file keeps the prepared static assets from requiring a Jekyll build. Relative asset paths support GitHub's repository URL prefix.

Publishing from `/docs` also serves the other files committed below that directory. Include only project material intended for that public site; local Obsidian vaults and private team messages are not part of this site directory.

Source: [GitHub's publishing-source documentation](https://docs.github.com/en/pages/getting-started-with-github-pages/configuring-a-publishing-source-for-your-github-pages-site), checked December 8, 2026. GitHub also supports Actions-based deployment, but this page does not need a custom build workflow.
