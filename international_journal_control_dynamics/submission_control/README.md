# IJDC submission: controller integration

Manuscript on the controller manager (`adaptive_controller_manager/`), the grip-aware
LTV-MPC (`mpc_path_tracking/`) and their integration with the on-track identifier, for the
*International Journal of Dynamics and Control* (Springer Nature `sn-jnl`). The
identification paper is a separate submission in `../submission/`; this one does not cite it.

Build with `./build.sh`, or `./build.sh --figures` to re-render `Figures/` first.

## What to upload

| File | Role |
| --- | --- |
| `main.tex`, `main.pdf` | Blinded manuscript, one `.tex` file as the template requires. |
| `sn-title-page.tex`, `sn-title-page.pdf` | Authors, affiliations, acknowledgements, contributions, repository links. |
| `Figures/*.pdf` | Every figure the manuscript includes, attached separately. |
| `references.bib` | Bibliography; every entry is cited. |
| `sn-jnl.cls`, `sn-nature.bst` | Template files; `sn-nature.bst` carries the `@inproceedings` fix. |
| `cover_letter.md`, `cover_letter.pdf` | Cover letter; `tools/render_cover_letter.py` renders it. |

`PAPER_AUDIT.md` holds the literature matrix, the contribution-evidence table, the
placeholders and the pre-submission checklist. It is not uploaded.

## Figures

`tools/make_figures.sh` renders `tools/tikz/{architecture,fsm}.tex` and copies the result
figures from `graphs/cmp_ours_vs_baseline_decay_mu/` (suffixed `_decay_mu`) and the raceline
from `paper_short/figures/`. The grip-budget figure is produced by
`benchmark_runner/compare_scenarios.py`, which parses each run's `adaptive_stack.log`
through `benchmark_runner/grip_budget_log.py`.
`tools/control_panels.py` renders the control-signal and handover figures from the two runs' `controller.csv`.
`tools/mu_panels.py` renders the friction figure from the two runs' `friction_mu_timeseries.csv`.
`tools/ablation_rho.py` renders the ablation figure (`Figures/ablation_rho_ref.pdf`) from the
`abl-*` runs, and `tools/paper_numbers.py` derives every Results number, the ablation
table included.

## Packaging

`make_zip.sh` packs `Figures/`, `main.tex`, `main.bbl`, `references.bib`, `sn-jnl.cls` and
`sn-nature.bst`, which compile on their own. `build.sh` and `tools/` stay out, because
`build.sh` names the authors in its blinding check. The title page and the cover letter are
uploaded separately. The identification-only files copied from `../submission/` were
deleted on 2026-09-25.
