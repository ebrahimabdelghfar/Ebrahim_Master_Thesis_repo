#!/usr/bin/env bash
# Builds the JEAS manuscript. Pass --figures to re-render Figures/ first.
set -euo pipefail
cd "$(dirname "$0")"

[ "${1:-}" = "--figures" ] && tools/make_figures.sh

rm -f main.aux main.bbl main.blg main.out
pdflatex -interaction=nonstopmode main >/dev/null || true
bibtex main >/dev/null
pdflatex -interaction=nonstopmode main >/dev/null || true
pdflatex -interaction=nonstopmode main >/dev/null || true
# Line numbering moves floats by a line on the third pass, so labels settle on the fourth.
pdflatex -interaction=nonstopmode main >/dev/null || true
if grep -qE 'There were undefined|Undefined control sequence|LaTeX Error|^!' main.log; then
  echo "Unresolved LaTeX references or errors remain in main.log" >&2
  exit 1
fi
echo "main.pdf: $(pdfinfo main.pdf | awk '/^Pages/{print $2}') pages," \
     "$(grep -c '^Overfull' main.log || true) overfull boxes"
