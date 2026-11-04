# Part D submission: controller integration

Version of `../international_journal_control_dynamics/submission_control/` rewritten for the
*Proceedings of the Institution of Mechanical Engineers, Part D: Journal of Automobile
Engineering* (Sage). Part D reviews single-anonymized, so the authors, affiliations and
repository links are in `main.tex`. The results, numbers and figures are the same as the IJDC
version. The text is condensed from about 8,400 to about 6,500 words (body text without floats
or maths), and seven figures and three tables (10 illustrations) remain in the main text.

Build with `./build.sh` (pdflatex, bibtex, pdflatex ×2 for `main` and `supplementary`), then
`./make_zip.sh` to pack the LaTeX sources.

## Part D rules applied

| Rule (Sage guidelines, Dec 2025) | How it is met |
| --- | --- |
| Word or LaTeX; Sage template optional | `sagej.cls` v1.20 with the `Review` (single-column) option |
| Sage Vancouver references; citations to preprints discouraged | `SageV.bst`, superscripts after punctuation; the two arXiv preprints of the IJDC version are replaced by their published IROS 2025 and IEEE IV 2024 versions |
| Unstructured abstract ≤ 300 words | 242 words |
| 5–10 keywords | 7 |
| About 5,000 words and up to 10 illustrations, longer if justified | About 6,600 words (justified in the cover letter); 7 figures plus 3 tables |
| Single-anonymized review | Authors and links in the manuscript |
| "Statements and Declarations" after the acknowledgements, each subheading present | Ethical considerations, consent to participate, consent for publication, conflicting interest, funding, data availability |
| Figures at 300 dpi, numbered in order of citation | Vector PDFs, fonts embedded; the raster colourbars of `raceline.pdf` and `laps_speed_decay_mu.pdf` re-rendered at 300 ppi into `Figures/` here only |

`sagej.cls` and `SageV.bst` come from the source of arXiv:2412.05197 (Sage's own demonstration
document, v1.20), because Sage's author gateway does not serve the zip to scripts.

## What moved to the supplement

`supplementary.tex` holds the literature matrix (Table S1), the element-status table (S2), the
interface table (S3), the admitted tire sets (S4), the manager's tick (Algorithm S1), the
manager timeline, per-lap path, lap-speed and identified-friction figures (S1–S4), and the
implementation-level limitations (Section S4).

## What to upload (ScholarOne, mc.manuscriptcentral.com/jauto)

| File | Role |
| --- | --- |
| `PartD-Supervised-MPC-Tire-Identification.zip` | LaTeX sources and figures; compiles on its own |
| `main.pdf` | Manuscript as built here |
| `supplementary.pdf` | Supplemental material |
| `cover_letter.md` | Cover letter; set the date before submitting |

The figures are copies of `../international_journal_control_dynamics/submission_control/Figures/`;
re-run that folder's `tools/make_figures.sh` and copy again if a run changes.
