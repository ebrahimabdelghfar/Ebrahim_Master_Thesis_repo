#!/usr/bin/env bash
# Builds the blinded manuscript and the title page of the IJDC controller
# submission. Pass --figures to re-render Figures/ first.
set -euo pipefail
cd "$(dirname "$0")"

bst_dir="$(cd "../40435_IJDC_ LaTeX Template/IJDC_ LaTeX Template" && pwd)"

[ "${1:-}" = "--figures" ] && tools/make_figures.sh

rm -f main.aux main.bbl main.blg main.out main.toc main.lof main.lot
pdflatex -interaction=nonstopmode main >/dev/null || true
BSTINPUTS="$bst_dir:${BSTINPUTS-}" BIBINPUTS="$PWD:$bst_dir:${BIBINPUTS-}" bibtex main >/dev/null
pdflatex -interaction=nonstopmode main >/dev/null || true
pdflatex -interaction=nonstopmode main >/dev/null || true
if grep -qE 'There were undefined|Undefined control sequence|LaTeX Error|^!' main.log; then
  echo "Unresolved LaTeX references or errors remain in main.log" >&2
  exit 1
fi
echo "main.pdf: $(pdfinfo main.pdf | awk '/^Pages/{print $2}') pages"

pdflatex -interaction=nonstopmode sn-title-page >/dev/null
echo "sn-title-page.pdf"

# The manuscript is what reviewers see, so nothing in it may name an author,
# an institution or a repository.
if pdftotext main.pdf - | grep -qiE 'abdelghfar|abuelanin|abdelaziz|elsayed|elshalakani|sherif|ain shams|autotronics|asurt|ASU_Bridge|github.com/ebrahim'; then
  echo "BLINDING LEAK in main.pdf" >&2; exit 1
fi
echo "blinding check: clean"
