# JEAS submission: controller integration

Version of the controller paper for the *Journal of Engineering and Applied
Science* (SpringerOpen, Springer Nature `sn-jnl` template v3.1 from
`../Journal_of_Engineering_and_Applied_Science_template/`). The body follows the
IJDC manuscript in `../international_journal_control_dynamics/submission_control/`.
Submit this version, the IJDC version or the Part D version in `../meche_paper/`,
never two at once.

Build with `./build.sh`, or `./build.sh --figures` to re-render `Figures/` first.
`./make_zip.sh` packs the editable sources, which compile on their own.

## How the IJDC manuscript was adapted

| JEAS requirement | Change |
| --- | --- |
| Single-anonymous review; title page with full names, institutional addresses and the corresponding author | Authors and affiliations in `main.tex`; no separate title page. The bridge carries its real name and the identification manuscript is named as unpublished work. |
| Sections: Introduction, Methods, Results, Discussion, Conclusions | Related work and the research gap are subsections of the Introduction; architecture, manager, MPC, integration and methodology are subsections of Methods; Limitations is a subsection of Discussion. |
| Abstract without references, few abbreviations; 3 to 10 keywords | RMS spelled out; six keywords. |
| Abbreviations defined at first use and listed | First uses defined; Abbreviations section before the Declarations. |
| Declarations: availability of data and materials, competing interests, funding, authors' contributions (initials), acknowledgements | Rewritten in that order and wording, with the software block the guidelines ask for. |
| Double line spacing, line and page numbers | `referee,lineno` class options. |
| Basic Springer reference style | `sn-basic.bst` with the `Numbered` option; the two arXiv references replaced by their IROS 2025 and IEEE IV 2024 versions, as in Part D. |
| Figure and table titles of at most 15 words, legend below the table, no colour in tables | Long captions split into a short title and a legend; table legends set with `tablenotes`. |
| Figures legible at 85 or 170 mm width, titles not inside the graphic, fonts embedded | See below. |

## Figures

`tools/make_figures.sh` copies the result figures from the IJDC submission and
the 300 ppi lap-speed figure from Part D, and redraws the figures that JEAS
needed changed:

- `architecture.pdf` and `fsm.pdf` from the IJDC TikZ sources, with the bridge
  named `Carla_ASU_Bridge`;
- `raceline.pdf` by `tools/raceline.py`, sized to 170 mm, with the dotted level at
  the surface's initial 0.70 g that the caption describes (the IJDC figure shows
  a 9.81 m/s² ceiling instead);
- `grip_budget_timeseries_by_scenario_decay_mu.pdf` and
  `mu_timeseries_by_scenario_decay_mu.pdf` by `tools/panels.py`, without the
  in-graphic suptitle and failure footer, at 170 mm width.

Every figure is between 152 and 191 mm wide natively, so production scales it by
0.89 to 1.12 to the 170 mm full width; the smallest body text is about 6 pt at
that size, and no figure exceeds the 225 mm height limit.
