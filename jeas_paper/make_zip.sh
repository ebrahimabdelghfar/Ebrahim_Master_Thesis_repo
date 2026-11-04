#!/usr/bin/env bash
# Packs the editable sources JEAS requires. They compile on their own with
# pdfLaTeX, because sn-basic.bst travels with them.
set -euo pipefail
cd "$(dirname "$0")"

zip_name="JEAS-Supervised-MPC-Tire-Identification.zip"

rm -f "$zip_name"
zip -r -q "$zip_name" Figures main.tex main.bbl references.bib sn-jnl.cls sn-basic.bst

echo "$zip_name: $(unzip -l "$zip_name" | awk 'END{print $2}') files"
