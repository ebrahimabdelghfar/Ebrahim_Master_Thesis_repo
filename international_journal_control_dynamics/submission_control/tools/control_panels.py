"""Draws the control signals of the two decaying-surface runs over the whole run and around the handover."""
import csv, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
R = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parents[1] / 'Figures'
sys.path.insert(0, str(R / 'adaptive_controller_benchmark/adaptive_controller_benchmark'))
from online_metrics import STATE_COLORS

STATES = ['BOOTSTRAP_PP', 'RUNNING_PP', 'SWITCHING_TO_MPC', 'RUNNING_MPC']
RUNS = [('ours-decay-mu', 'Excitation-S4D-Pinn'), ('Baseline-NN-MSE-decay-mu', 'Baseline-NN-MSE')]
SIGNALS = [('e_y_m', 'tab:blue', '$e_y$ [m]', 'Lateral error'),
           ('heading_error_rad', 'tab:red', r'$e_\psi$ [rad]', 'Heading error'),
           ('v_x_mps', 'tab:green', '$v_x$ [m/s]', 'Speed'),
           ('mpc_solve_time_ms', 'tab:purple', r'$t_\mathrm{solve}$ [ms]', 'MPC solve time')]
FAILURE = '#b00020'
plt.rcParams.update({'font.size': 8})


def load(run):
    c = list(csv.DictReader(open(R / f'graphs/control/{run}/raw/controller.csv')))
    num = lambda v: float(v) if v not in ('', 'nan') else np.nan
    keys = ['t_run_s', 'steering_cmd_rad', 'speed_cmd_mps'] + [s[0] for s in SIGNALS]
    d = {k: np.array([num(r[k]) for r in c]) for k in keys}
    d['state'] = np.array([r['state'] for r in c])
    d['lap'] = int(c[-1]['lap_idx'])
    return d


data = {run: load(run) for run, _ in RUNS}
fig, axes = plt.subplots(len(SIGNALS), len(RUNS), figsize=(6.0, 6.4), sharex='col')
for col, (run, name) in enumerate(RUNS):
    d = data[run]
    t = d['t_run_s']
    edges = np.flatnonzero(d['state'][1:] != d['state'][:-1]) + 1
    failed = run.startswith('Baseline')
    for row, (key, color, ylabel, _) in enumerate(SIGNALS):
        ax = axes[row, col]
        for a, b in zip(np.r_[0, edges], np.r_[edges, len(t)]):
            ax.axvspan(t[a], t[b - 1], color=STATE_COLORS[d['state'][a]], alpha=0.15, linewidth=0)
        ax.plot(t, d[key], color=color, linewidth=0.7)
        if failed:
            ax.axvline(t[-1], color=FAILURE, linestyle='-.', linewidth=1.2)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
    title = f'{name}\nfailed in lap {d["lap"]}' if failed else f'{name}\ncompleted'
    axes[0, col].set_title(title, fontweight='bold', color=FAILURE if failed else 'black')
    axes[-1, col].set_xlabel('Run time $t$ [s]')

shading = [Patch(color=STATE_COLORS[s], alpha=0.3, label=s) for s in STATES]
traces = [Line2D([], [], color=color, linewidth=1.4, label=label) for _, color, _, label in SIGNALS]
traces.append(Line2D([], [], color=FAILURE, linestyle='-.', linewidth=1.2, label='Run gave up here'))
fig.legend(handles=shading, loc='upper center', bbox_to_anchor=(0.5, 1.0), ncol=len(shading),
           fontsize=7, title='Background: supervisor state', title_fontsize=7)
fig.legend(handles=traces, loc='upper center', bbox_to_anchor=(0.5, 0.935), ncol=len(traces),
           fontsize=7, title='Lines: signal', title_fontsize=7)
fig.tight_layout(rect=(0, 0, 1, 0.855))
fig.savefig(OUT / 'control_timeseries_panels_by_scenario_decay_mu.pdf')

# Seconds shown before and after the start of SWITCHING_TO_MPC.
BEFORE, AFTER = 3.0, 5.0
fig, axes = plt.subplots(3, len(RUNS), figsize=(6.0, 4.6), sharex='col')
for col, (run, name) in enumerate(RUNS):
    d = data[run]
    switch = np.flatnonzero(d['state'] == 'SWITCHING_TO_MPC')
    t0, t1 = d['t_run_s'][switch[0]], d['t_run_s'][switch[-1]]
    m = (d['t_run_s'] >= t0 - BEFORE) & (d['t_run_s'] <= t0 + AFTER)
    t = d['t_run_s'][m] - t0
    rows = [([('speed_cmd_mps', 'black', '--', 'Commanded speed'), ('v_x_mps', 'tab:green', '-', 'Speed $v_x$')],
             '$v$ [m/s]'),
            ([('steering_cmd_rad', 'tab:brown', '-', 'Steering command')], r'$\delta$ [rad]'),
            ([('e_y_m', 'tab:blue', '-', 'Lateral error $e_y$')], '$e_y$ [m]')]
    for ax, (series, ylabel) in zip(axes[:, col], rows):
        ax.axvspan(-BEFORE, 0.0, color=STATE_COLORS['RUNNING_PP'], alpha=0.15, linewidth=0)
        ax.axvspan(0.0, t1 - t0, color=STATE_COLORS['SWITCHING_TO_MPC'], alpha=0.3, linewidth=0)
        ax.axvspan(t1 - t0, AFTER, color=STATE_COLORS['RUNNING_MPC'], alpha=0.15, linewidth=0)
        for key, color, style, label in series:
            ax.plot(t, d[key][m], color=color, linestyle=style, linewidth=1.0, label=label)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
    axes[0, col].set_title(f'{name}\nswitch at $t$ = {t0:.1f} s', fontweight='bold')
    axes[-1, col].set_xlabel('Time since the switch started [s]')

shading = [Patch(color=STATE_COLORS[s], alpha=0.3, label=s) for s in STATES[1:]]
traces = [Line2D([], [], color='black', linestyle='--', linewidth=1.2, label='Commanded speed'),
          Line2D([], [], color='tab:green', linewidth=1.2, label='Speed $v_x$'),
          Line2D([], [], color='tab:brown', linewidth=1.2, label='Steering command'),
          Line2D([], [], color='tab:blue', linewidth=1.2, label='Lateral error $e_y$')]
fig.legend(handles=shading, loc='upper center', bbox_to_anchor=(0.5, 1.0), ncol=len(shading),
           fontsize=7, title='Background: supervisor state', title_fontsize=7)
fig.legend(handles=traces, loc='upper center', bbox_to_anchor=(0.5, 0.905), ncol=len(traces),
           fontsize=7, title='Lines: signal', title_fontsize=7)
fig.tight_layout(rect=(0, 0, 1, 0.83))
fig.savefig(OUT / 'handover_decay_mu.pdf')
