"""Redraws the grip-budget and friction figures without in-graphic titles or footers.

JEAS wants figure titles and legends in the manuscript, not in the graphic, so
the suptitle and the failure footer of the IJDC versions are dropped here; the
captions state which run failed.
"""
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

R = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parents[1] / 'Figures'
RUNS = [('ours-decay-mu', 'Excitation-S4D-Pinn', 'tab:blue'),
        ('Baseline-NN-MSE-decay-mu', 'Baseline-NN-MSE', 'tab:orange')]
plt.rcParams.update({'font.size': 8, 'pdf.fonttype': 42})


def run_end(run):
    rows = csv.DictReader(open(R / f'graphs/control/{run}/raw/controller.csv'))
    return max(float(r['t_run_s']) for r in rows)


def grip_budget():
    rows = list(csv.DictReader(open(R / 'graphs/cmp_ours_vs_baseline_decay_mu/'
                                        'grip_budget_timeseries_by_scenario.csv')))
    fig, axes = plt.subplots(len(RUNS), 1, figsize=(6.69, 5.0))
    for ax, (run, name, color) in zip(axes, RUNS):
        end = run_end(run)
        for key, label, style, c in (
                ('plant_mu_g', 'Plant $\\mu g$', '-', 'black'),
                ('grip_ceiling_mps2', 'Grip ceiling', ':', '0.55'),
                ('lateral_cap_mps2', 'Lateral cap', '-', color),
                ('reference_peak_mps2', 'Reference peak $v^2|\\kappa|$', '--', '0.25')):
            m = [r for r in rows if r['scenario'] == f'{name}-decay-mu' and r['series'] == key]
            t = [float(r['t_s']) for r in m]
            v = [float(r['value_mps2']) for r in m]
            # Each logged value holds until the next one, the last to the end of the run.
            t, v = t + [end], v + [v[-1]]
            if key == 'plant_mu_g':
                ax.plot(t, v, color=c, linewidth=1.0, label=label)
            else:
                ax.step(t, v, where='post', linestyle=style, color=c, label=label)
        ax.set_title(name)
        ax.set_xlabel('Run time $t_{run}$ [s]')
        ax.set_ylabel('Lateral acceleration [m/s$^2$]')
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=7, loc='upper right')
    fig.tight_layout()
    fig.savefig(OUT / 'grip_budget_timeseries_by_scenario_decay_mu.pdf')


def friction():
    fig, axes = plt.subplots(len(RUNS), 2, figsize=(6.69, 4.4))
    for row, (run, name, color) in enumerate(RUNS):
        c = list(csv.DictReader(open(R / f'graphs/identification/{run}/friction_mu_timeseries.csv')))
        for col, axle in enumerate(['front', 'rear']):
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
    fig.tight_layout()
    fig.savefig(OUT / 'mu_timeseries_by_scenario_decay_mu.pdf')


grip_budget()
friction()
