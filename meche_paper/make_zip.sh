#!/usr/bin/env bash
# Packs the Part D LaTeX sources, which compile on their own. Run ./build.sh first
# so that main.bbl is current. supplementary.pdf and the cover letter are uploaded
# as separate files.
set -euo pipefail
cd "$(dirname "$0")"

zip_name="PartD-Supervised-MPC-Tire-Identification.zip"
figures=$(grep -oE 'Figures/[^}]+\.pdf' main.tex)

rm -f "$zip_name"
zip -q "$zip_name" main.tex main.bbl references.bib units.tex sagej.cls SageV.bst $figures

echo "$zip_name: $(unzip -l "$zip_name" | awk 'END{print $2}') files"
