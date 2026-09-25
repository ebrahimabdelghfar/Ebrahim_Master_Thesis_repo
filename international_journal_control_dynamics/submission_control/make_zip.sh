#!/usr/bin/env bash
# Packs the IJDC submission sources. sn-nature.bst must travel with them: the
# journal's BibTeX run has no BSTINPUTS pointing at the template folder.
# build.sh and tools/ stay out: build.sh names the authors in its blinding check.
set -euo pipefail
cd "$(dirname "$0")"

zip_name="Identification-Aware-Supervised-MPC-Path-Tracking.zip"

rm -f "$zip_name"
zip -r -q "$zip_name" \
  Figures main.tex main.bbl references.bib sn-jnl.cls sn-nature.bst

echo "$zip_name: $(unzip -l "$zip_name" | awk 'END{print $2}') files"
