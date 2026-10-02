#!/usr/bin/env bash
# Builds the Part D manuscript and its supplementary material.
set -euo pipefail
cd "$(dirname "$0")"

build() {
  rm -f "$1".aux "$1".bbl "$1".blg "$1".out
  pdflatex -interaction=nonstopmode "$1" >/dev/null || true
  bibtex "$1" >/dev/null
  pdflatex -interaction=nonstopmode "$1" >/dev/null || true
  pdflatex -interaction=nonstopmode "$1" >/dev/null || true
  if grep -qE 'There were undefined|Undefined control sequence|LaTeX Error|^!' "$1".log; then
    echo "Unresolved LaTeX references or errors remain in $1.log" >&2
    exit 1
  fi
  echo "$1.pdf: $(pdfinfo "$1".pdf | awk '/^Pages/{print $2}') pages"
}

build main
build supplementary

