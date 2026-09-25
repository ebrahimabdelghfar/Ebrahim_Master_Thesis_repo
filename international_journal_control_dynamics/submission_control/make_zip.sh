#!/usr/bin/env bash
# Packs the IJDC submission sources. sn-nature.bst must travel with them: the
# journal's BibTeX run has no BSTINPUTS pointing at the template folder.
set -euo pipefail
cd "$(dirname "$0")"

zip_name="Excitation-Aware-On-Track-System-Identification-at-Full-Scale.zip"

rm -f "$zip_name"
zip -r -q "$zip_name" \
  Figures tools build.sh main.tex supplementary.tex references.bib \
  sn-jnl.cls sn-nature.bst \
  -x '*__pycache__*'

echo "$zip_name: $(unzip -l "$zip_name" | awk 'END{print $2}') files"
