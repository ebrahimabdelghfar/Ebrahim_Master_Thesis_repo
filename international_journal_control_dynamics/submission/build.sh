#!/usr/bin/env bash
# Builds the three PDFs of the IJDC submission. Pass --figures to re-render
# Figures/ from paper_short first.
set -euo pipefail
cd "$(dirname "$0")"

bst_dir="$(cd "../40435_IJDC_ LaTeX Template/IJDC_ LaTeX Template" && pwd)"

[ "${1:-}" = "--figures" ] && tools/make_figures.sh

for doc in main supplementary; do
  rm -f "$doc.aux" "$doc.bbl" "$doc.blg" "$doc.out" "$doc.toc" \
    "$doc.lof" "$doc.lot"
  pdflatex -interaction=nonstopmode "$doc" >/dev/null
  BSTINPUTS="$bst_dir:${BSTINPUTS-}" \
    BIBINPUTS="$PWD:$bst_dir:${BIBINPUTS-}" bibtex "$doc" >/dev/null
  pdflatex -interaction=nonstopmode "$doc" >/dev/null
  pdflatex -interaction=nonstopmode "$doc" >/dev/null
  if grep -qE 'There were undefined|Undefined control sequence|LaTeX Error' "$doc.log"; then
    echo "Unresolved LaTeX references or errors remain in $doc.log" >&2
    exit 1
  fi
  echo "$doc.pdf: $(pdfinfo "$doc.pdf" | awk '/^Pages/{print $2}') pages"
done

pdflatex -interaction=nonstopmode sn-title-page >/dev/null
echo "sn-title-page.pdf"

# The manuscript and the supplement are what reviewers see, so nothing in them
# may name an author, an institution or a repository.
if pdftotext main.pdf - | grep -qiE 'abdelghfar|abuelanin|abdelaziz|elsayed|ain shams|autotronics|asurt|ASU_Bridge|github.com/ebrahim'; then
  echo "BLINDING LEAK in main.pdf" >&2; exit 1
fi
if pdftotext supplementary.pdf - | grep -qiE 'abdelghfar|abuelanin|abdelaziz|elsayed|ain shams|autotronics|asurt|ASU_Bridge|github.com/ebrahim'; then
  echo "BLINDING LEAK in supplementary.pdf" >&2; exit 1
fi
echo "blinding check: clean"
