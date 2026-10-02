"""Draws the identified peak factor against the plant friction of the two decaying-surface runs, per axle."""
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
R = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parents[1] / 'Figures'

RUNS = [('ours-decay-mu', 'Excitation-S4D-Pinn', 'tab:blue'),
        ('Baseline-NN-MSE-decay-mu', 'Baseline-NN-MSE', 'tab:orange')]
AXLES = ['front', 'rear']
FAILURE = '#b00020'
plt.rcParams.update({'font.size': 8})

fig, axes = plt.subplots(len(RUNS), len(AXLES), figsize=(6.0, 4.2))
for row, (run, name, color) in enumerate(RUNS):
    c = list(csv.DictReader(open(R / f'graphs/identification/{run}/friction_mu_timeseries.csv')))
    failed = run.startswith('Baseline')
    if failed:
        lap = list(csv.DictReader(open(R / f'graphs/control/{run}/raw/controller.csv')))[-1]['lap_idx']
    for col, axle in enumerate(AXLES):
        ax = axes[row, col]
        m = [r for r in c if r['signal'] == f'{axle}_mu']
        t, gt, est = (np.array([float(r[k]) for r in m]) for k in ('t_s', 'ground_truth', 'estimate'))
        ax.plot(t, gt, color='black', linewidth=1.0, alpha=0.7, label='Plant $\\mu$')
        ax.plot(t, est, color=color, linewidth=1.2, linestyle='--', label='Identified $D$')
        ax.set_title(f'{name}, {axle} axle')
        ax.set_ylabel('$\\mu$ / $D$ [-]')
        ax.set_xlabel('Time since first sample [s]')
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=7)
fig.text(0.5, 0.01, f'Baseline-NN-MSE failed in lap {lap}', ha='center', va='bottom',
         fontsize=9, color=FAILURE)
fig.tight_layout(rect=(0, 0.04, 1, 1))
fig.savefig(OUT / 'mu_timeseries_by_scenario_decay_mu.pdf')
