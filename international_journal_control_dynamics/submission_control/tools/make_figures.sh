#!/usr/bin/env bash
# Renders the TikZ diagrams under tools/tikz/ into standalone PDFs in Figures/
# and copies every result figure the manuscript includes. The journal requires
# one .tex file with figures attached separately, so no TikZ source reaches it.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
SUB="$(dirname "$HERE")"
REPO="$(cd "$SUB/../.." && pwd)"
OUT="$SUB/Figures"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

mkdir -p "$OUT"

for f in architecture fsm; do
  { cat <<'PRE'
\documentclass[tikz,border=2pt]{standalone}
\usepackage{amsmath,amssymb}
\usetikzlibrary{positioning,arrows.meta,fit,backgrounds,calc}
\newcommand{\bridge}{\textsc{SimBridge}}
\newcommand{\SI}[2]{#1\,\text{#2}}
\newcommand{\hertz}{Hz}\newcommand{\second}{s}
\begin{document}
PRE
    cat "$HERE/tikz/$f.tex"
    echo '\end{document}'; } > "$WORK/$f.tex"
  ( cd "$WORK" && pdflatex -interaction=nonstopmode -halt-on-error "$f.tex" >/dev/null )
  cp "$WORK/$f.pdf" "$OUT/$f.pdf"
  echo "rendered $f.pdf"
done

cp "$REPO/paper_short/figures/raceline.pdf" "$OUT/raceline.pdf"

d="$REPO/graphs/cmp_ours_vs_baseline_decay_mu"
for fig in control_timeseries_panels_by_scenario \
           mu_timeseries_by_scenario grip_budget_timeseries_by_scenario; do
  cp "$d/$fig.pdf" "$OUT/${fig}_decay_mu.pdf"
done
python3 "$HERE/ablation_rho.py"
python3 "$HERE/lap_figures.py"
echo "figures in $OUT"
