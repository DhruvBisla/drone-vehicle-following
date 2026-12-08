# Report, presentation and GitHub project page

**Current priority:** paper updates are paused while implementation and experiments proceed. Retain the existing draft; concise README and project-page progress may continue without rebuilding or publishing a new paper PDF.

## Paper direction

Use the organization of a robotics research paper: abstract, motivation/related work, problem formulation, method, experimental setup, results, limitations and conclusion. Prefer a clear system figure, well-defined mathematical notation and reproducible comparisons over decorative formatting.

The course's 3–5 page limit takes precedence over a conference template's page allowance. The user selected the previous-semester TEAM1 report as the visual reference; the current draft uses an IEEE-style two-column layout and builds to four pages including references. See [paper/README.md](../paper/README.md) for build instructions and evidence pointers. The report covers 36 archived simulation trials, including eight failed partial runs, and distinguishes measured results from remaining limitations.

The five-minute presentation and its YouTube link remain unfinished; the abstract must contain the actual link before submission. Keep group attribution accurate: Dhruv Bisla, Yucheng Yang, and Yankang Liu. Completing the workflow independently for learning does not change the group membership listed in the original overview. The course also requires a separate individual peer/self evaluation; the report/video and evaluation share the supplied December 15, 2026, 11:59 PM deadline.

## GitHub publication milestone

The static project page is prepared locally in [`docs/`](./), with [`index.html`](index.html), [`site.css`](site.css), [`site.js`](site.js), `.nojekyll`, and assets. The existing team repository is [DhruvBisla/drone-vehicle-following](https://github.com/DhruvBisla/drone-vehicle-following); the user authorized work on its `yucheng` branch. **The page has not been deployed.** Local files, a successful preview, and a repository push do not by themselves establish a live GitHub Pages site.

The planned GitHub Pages source is **Deploy from a branch → `yucheng` → `/docs`**. This uses the existing static files; there is no separate future `site/` directory or required build workflow. The page organizes:

1. Project title, authors and a concise research question.
2. Paper and code links, with unfinished presentation status stated explicitly.
3. Architecture diagram and a representative simulation demo.
4. Supported findings, comparison plots and limitations.
5. Reproduction instructions and dated project progress.

The public findings must retain the report's scope: point-target visibility is different from whole-car box framing, soft separation constraints can be violated, the original baseline's partial runs are failures rather than full-run scores, and timing is from a shared desktop with some deadline overruns. No hardware, stochastic robustness, formal stability, or recursive-feasibility guarantee has been established.

Obsidian remains the working progress record; code and Git history track implementation. The page summarizes selected public progress and does not mirror private notes or teammates' messages. Raw communication screenshots, personal contact details, peer evaluations, and unapproved private notes are excluded.

At the publication milestone, review the actual page content and repository Pages configuration, enable the agreed branch/folder source, then verify the generated live URL and linked assets. Until that verification, keep the status as prepared and unpublished. No DOI, acceptance badge, fabricated result, or placeholder video link should appear as if it were real.
