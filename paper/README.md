# Research report workspace

`main.tex` is an editable preliminary simulation draft, not a finished paper. It reports the matched 18-second current-state CV / perfect-lookahead runs saved in `../outputs/comparison-20261208/summary.json`, and distinguishes those measurements from planned validation. Replace each **Draft action** as the project develops. Related work and broader experiments remain incomplete.

## Format decision

The intended result is a concise research paper with a clear question, explicit assumptions, method, reproducible experiments, measured results, and limitations. This uses a neutral single-column article layout inspired by that structure, with no CoRL submission or acceptance branding. It does not claim to be an official CoRL template.

The course handout supplied in this chat takes priority: **3–5 pages**, a **five-minute presentation** uploaded to YouTube with its link **inside the abstract**, and a separate individual peer/self evaluation. Both final submissions are due **December 15, 2026, 11:59 PM** according to the supplied screenshot. The screenshot does not clarify whether references count in the page limit, so keep the complete PDF within five pages unless the instructor clarifies otherwise.

Official CoRL 2026 author guidance uses different length and video guidance, and requires a limitations discussion. Borrow its emphasis on reproducibility and limitations, not its submission requirements. The actual conference template is linked from the official author page; it can be adopted later if explicitly needed.

## Build and preview

Open the **course root** (`me_c231a`) in VS Code so the existing `.vscode/settings.json` is active. Open `final_project/paper/main.tex`, save, and use LaTeX Workshop's PDF preview. The existing first recipe uses MacTeX, `latexmk`, and XeLaTeX, with PDF output next to the source in `build/`.

Equivalent terminal command, from `final_project/paper/`:

```sh
PATH="/Library/TeX/texbin:$PATH" /Library/TeX/texbin/latexmk -xelatex -synctex=1 -interaction=nonstopmode -file-line-error -halt-on-error -outdir=build main.tex
```

Dependencies are regular MacTeX packages and the TeX Gyre Termes/Heros fonts supplied with TeX Live. Sources and bibliography remain editable; no agent-only environment is needed. `figures/pipeline.tex` is an editable TikZ diagram included directly in the document.

## Suggested final page budget

| Material | Approximate space |
|---|---:|
| Abstract, introduction, related work | 0.75–1 page |
| Model, assumptions, MPC formulation | 1–1.5 pages |
| Experimental setup and measured results | 1–1.5 pages |
| Limitations, conclusion, references | Remaining space up to 5 pages |

This is a writing plan, not evidence of completed work. Choose figures that answer the research question. Keep the simulation source of each figure traceable to a saved run. Do not convert a smoke test into a performance claim.

## Source pointers

- [CoRL 2026 author instructions](https://www.corl.org/contributions/instruction-for-authors): official current template link, page limits, limitations and reproducibility guidance. Checked December 8, 2026.
- [Official CoRL template repository](https://github.com/CoRL-conference/LaTeX-template): historical template source; its visible style is `corl_2023.sty`, so it should not be mistaken for the current year's template.
- [MuJoCo overview](https://mujoco.readthedocs.io/en/stable/overview.html): source for what the simulator provides, not evidence that this project's plant is validated.
- Course requirements, one-page proposal, instructor feedback, and team discussion: screenshots supplied by the user in this chat. No screenshot or personal chat content should be included in a public project page by default.
