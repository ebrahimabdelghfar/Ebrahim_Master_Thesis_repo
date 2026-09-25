"""Plots rho_ref(t) of the seven ablation arms to Figures/ablation_rho_ref.pdf."""
import csv, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
R = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(R / 'benchmark_runner'))
import grip_budget_log as g

# Arms drawn in colour; the rest are grey context.
ARMS = [('abl-full', 'Full budget', 'tab:blue'), ('abl-no-sigma', 'No tightening', 'tab:green'),
        ('abl-no-axle', 'No binding-axle factor', 'tab:purple'),
        ('abl-no-grip-budget', 'No grip budget', 'tab:pink'),
        ('abl-no-fastmu', 'Other arms', '0.6'), ('abl-no-shape', None, '0.6'),
        ('abl-no-ellipse', None, '0.6')]

fig, ax = plt.subplots(figsize=(7.0, 3.0))
for arm, label, color in reversed(ARMS):
    c = list(csv.DictReader(open(R / f'graphs/control/{arm}/raw/controller.csv')))
    t = np.array([float(r['t_run_s']) for r in c]); ey = np.array([float(r['e_y_m']) for r in c])
    mpc = np.array([r['state'] == 'RUNNING_MPC' for r in c])
    mu = [r for r in csv.DictReader(open(R / f'graphs/identification/{arm}/raw/mu_commanded.csv'))
          if r['schedule'] != 'restore']
    mt = np.array([float(r['t_s']) for r in mu]); mv = np.array([float(r['commanded_tire_friction']) for r in mu])
    gb = g.parse(open(R / f'graphs/control/{arm}/raw/adaptive_stack.log', errors='replace'))
    rt = np.array([r['t_run_s'] for r in gb]); rp = np.array([r['reference_peak_mps2'] for r in gb])
    off = np.where(mpc & (np.abs(ey) > 1.0))[0]
    end = t[off[0]] if len(off) else t[-1]
    keep = mpc & (t <= end)
    k = np.searchsorted(rt, t[keep], side='right') - 1
    rho = rp[k] / (0.70 * 9.81 * np.interp(t[keep], mt, mv))
    grey = color == '0.6'
    ax.plot(t[keep], rho, color=color, linewidth=1.0 if grey else 1.4, label=label, zorder=1 if grey else 2)
    if len(off):
        ax.plot(end, rho[-1], 'x', color=color, markersize=9, markeredgewidth=2, zorder=3)
ax.axhline(1.0, color='black', linewidth=0.8, linestyle='--')
ax.set_xlabel('Run time $t$ [s]')
ax.set_ylabel(r'$\rho_{\mathrm{ref}}$')
ax.grid(True, alpha=0.3)
h, l = ax.get_legend_handles_labels()
order = [l.index(a[1]) for a in ARMS if a[1]]
ax.legend([h[i] for i in order], [l[i] for i in order], fontsize=7, loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=5, frameon=False)
fig.tight_layout()
fig.savefig(Path(__file__).resolve().parents[1] / 'Figures' / 'ablation_rho_ref.pdf')
