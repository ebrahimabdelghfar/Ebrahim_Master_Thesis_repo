"""Draws the per-lap driven paths and the supervisor-state timelines of the two decaying-surface runs."""
import csv, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
R = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parents[1] / 'Figures'
sys.path.insert(0, str(R / 'adaptive_controller_benchmark/adaptive_controller_benchmark'))
from online_metrics import STATE_COLORS

STATES = ['BOOTSTRAP_PP', 'RUNNING_PP', 'SWITCHING_TO_MPC', 'RUNNING_MPC', 'SWITCHING_TO_PP', 'EMERGENCY_HALT']
RUNS = [('ours-decay-mu', 'Excitation-S4D-Pinn'), ('Baseline-NN-MSE-decay-mu', 'Baseline-NN-MSE')]
plt.rcParams.update({'font.size': 8})


def load(run):
    c = list(csv.DictReader(open(R / f'graphs/control/{run}/raw/controller.csv')))
    f = lambda k: np.array([float(r[k]) for r in c])
    return dict(t=f('t_run_s'), x=f('pos_x_m'), y=f('pos_y_m'), ey=f('e_y_m'), v=f('v_x_mps'),
                lap=f('lap_idx').astype(int),
                state=np.array([r['state'] for r in c]))


track = np.genfromtxt(R / 'traj_race_cl.csv', delimiter=';', comments='#')[:, 1:3]
data = {run: load(run) for run, _ in RUNS}

fig, axes = plt.subplots(2, 4, figsize=(7.0, 4.6))
for row, (run, name) in enumerate(RUNS):
    d = data[run]
    failed = run.startswith('Baseline')
    laps = sorted(set(d['lap']) - {0})
    for col in range(4):
        ax = axes[row, col]
        ax.set_aspect('equal')
        ax.set_xticks([]); ax.set_yticks([])
        if col >= len(laps):
            ax.axis('off')
            continue
        lap = laps[col]
        m = d['lap'] == lap
        pts = np.column_stack([d['x'][m], d['y'][m]])
        ax.plot(*track.T, color='0.6', linewidth=0.6, linestyle='--', zorder=1)
        seg = np.stack([pts[:-1], pts[1:]], axis=1)
        ax.add_collection(LineCollection(seg, colors=[STATE_COLORS[s] for s in d['state'][m][:-1]],
                                         linewidths=1.2, zorder=2))
        title = 'Run-out' if lap == 4 else f'Lap {lap}'
        if failed and lap == laps[-1]:
            title += ' (off track)'
            off = np.where(m & (d['state'] == 'RUNNING_MPC') & (np.abs(d['ey']) > 1.0))[0][0]
            ax.plot(d['x'][off], d['y'][off], 'o', mfc='none', mec='black', ms=6, mew=1.0, zorder=3)
            ax.plot(*pts[-1], 'X', color='#b00020', ms=7, mec='white', mew=0.6, zorder=4)
        ax.set_title(title, fontsize=8)
        if col == 0:
            ax.set_ylabel(name)
handles = [Line2D([], [], color='0.6', linestyle='--', label='Raceline')]
handles += [Patch(color=STATE_COLORS[s], label=s) for s in
            ['RUNNING_PP', 'SWITCHING_TO_MPC', 'RUNNING_MPC']]
handles += [Line2D([], [], marker='o', mfc='none', mec='black', linestyle='none', label=r'$|e_y|>1$ m'),
            Line2D([], [], marker='X', color='#b00020', linestyle='none', label='Collision')]
fig.legend(handles=handles, loc='center', bbox_to_anchor=(0.875, 0.25), fontsize=7, frameon=False)
fig.tight_layout()
fig.savefig(OUT / 'laps_track_decay_mu.pdf')

fig, axes = plt.subplots(2, 1, figsize=(7.0, 3.0), sharex=True)
for ax, (run, name) in zip(axes, RUNS):
    d = data[run]
    y = np.array([STATES.index(s) for s in d['state']])
    edges = np.flatnonzero(np.diff(y)) + 1
    for a, b in zip(np.r_[0, edges], np.r_[edges, len(y)]):
        s = d['state'][a]
        ax.plot([d['t'][a], d['t'][b - 1] if b - 1 > a else d['t'][a] + 0.5], [y[a]] * 2,
                color=STATE_COLORS[s], linewidth=4, solid_capstyle='butt')
    if run.startswith('Baseline'):
        off = np.where((d['state'] == 'RUNNING_MPC') & (np.abs(d['ey']) > 1.0))[0][0]
        ax.axvline(d['t'][off], color='black', linewidth=0.8, linestyle=':')
        ax.axvline(d['t'][-1], color='#b00020', linewidth=0.8, linestyle='-.')
    ax.set_yticks(range(len(STATES)))
    ax.set_yticklabels([s for s in STATES], fontsize=6)
    ax.set_ylim(-0.5, len(STATES) - 0.5)
    ax.set_title(name, fontsize=8, loc='left')
    ax.grid(True, alpha=0.3)
axes[-1].set_xlabel('Run time $t$ [s]')
fig.tight_layout()
fig.savefig(OUT / 'fsm_timeline_decay_mu.pdf')

d = data[RUNS[0][0]]
laps = sorted(set(d['lap']) - {0})
norm = plt.Normalize(np.floor(d['v'][d['lap'] > 0].min()), np.ceil(d['v'].max()))
fig, axes = plt.subplots(1, len(laps), figsize=(7.0, 2.4))
for ax, lap in zip(axes, laps):
    m = d['lap'] == lap
    pts = np.column_stack([d['x'][m], d['y'][m]])
    ax.plot(*track.T, color='0.6', linewidth=0.6, linestyle='--', zorder=1)
    lines = LineCollection(np.stack([pts[:-1], pts[1:]], axis=1), cmap='plasma', norm=norm,
                           linewidths=1.6, zorder=2)
    lines.set_array(d['v'][m][:-1])
    ax.add_collection(lines)
    ax.set_aspect('equal')
    ax.set_xticks([]); ax.set_yticks([])
    name = 'Run-out' if lap == 4 else f'Lap {lap}'
    ax.set_title(f'{name}, mean {d["v"][m].mean():.1f} m/s', fontsize=8)
fig.colorbar(lines, ax=axes, fraction=0.025, pad=0.02, label='$v_x$ [m/s]')
fig.savefig(OUT / 'laps_speed_decay_mu.pdf', bbox_inches='tight')
