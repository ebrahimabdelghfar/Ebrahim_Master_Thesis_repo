#!/usr/bin/env bash
# Fills Figures/ for the JEAS manuscript. The result figures come from the IJDC
# submission, the 300 ppi lap-speed figure from the Part D version, and the
# figures JEAS needs changed are redrawn here: the diagrams name the simulator
# bridge, the raceline's dotted level is the initial surface friction, and the
# grip-budget and friction figures carry no in-graphic title or footer.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
SUB="$(dirname "$HERE")"
REPO="$(dirname "$SUB")"
IJDC="$REPO/international_journal_control_dynamics/submission_control"
OUT="$SUB/Figures"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

mkdir -p "$OUT"
for f in ablation_rho_ref control_timeseries_panels_by_scenario_decay_mu \
         fsm_timeline_decay_mu handover_decay_mu laps_track_decay_mu; do
  cp "$IJDC/Figures/$f.pdf" "$OUT/"
done
cp "$REPO/meche_paper/Figures/laps_speed_decay_mu.pdf" "$OUT/"

for f in architecture fsm; do
  { cat <<'PRE'
\documentclass[tikz,border=2pt]{standalone}
\usepackage{amsmath,amssymb}
\usetikzlibrary{positioning,arrows.meta,fit,backgrounds,calc}
\newcommand{\bridge}{\textsc{Carla\_ASU\_Bridge}}
\newcommand{\SI}[2]{#1\,\text{#2}}
\newcommand{\hertz}{Hz}\newcommand{\second}{s}
\begin{document}
PRE
    cat "$IJDC/tools/tikz/$f.tex"
    echo '\end{document}'; } > "$WORK/$f.tex"
  ( cd "$WORK" && pdflatex -interaction=nonstopmode -halt-on-error "$f.tex" >/dev/null )
  cp "$WORK/$f.pdf" "$OUT/$f.pdf"
done

python3 "$HERE/raceline.py" >/dev/null
python3 "$HERE/panels.py"
echo "figures in $OUT: $(ls "$OUT" | wc -l)"
