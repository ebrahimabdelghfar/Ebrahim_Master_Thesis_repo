"""Every number the control paper quotes, derived from graphs/ artefacts."""
import csv, json, math, re, sys
import numpy as np
R = str(__import__('pathlib').Path(__file__).resolve().parents[3]) + '/'
sys.path.insert(0, R + 'benchmark_runner')
import grip_budget_log as g
out = {}
def rows(p): return list(csv.DictReader(open(p)))
for arm in ('ours-decay-mu', 'Baseline-NN-MSE-decay-mu', 'abl-full', 'abl-no-fastmu', 'abl-no-sigma',
            'abl-no-shape', 'abl-no-axle', 'abl-no-ellipse', 'abl-no-grip-budget'):
    o = out[arm] = {}
    c = rows(R + f'graphs/control/{arm}/raw/controller.csv')
    t = np.array([float(r['t_run_s']) for r in c]); st = np.array([r['state'] for r in c])
    ey = np.array([float(r['e_y_m']) for r in c]); eh = np.array([float(r['heading_error_rad']) for r in c])
    vx = np.array([float(r['v_x_mps']) for r in c])
    sol = np.array([float(r['mpc_solve_time_ms']) if r['mpc_solve_time_ms'] else np.nan for r in c])
    o['run_end_s'] = t[-1]
    tr = [(t[i], st[i]) for i in range(len(st)) if i == 0 or st[i] != st[i-1]]
    o['transitions'] = [(round(a, 2), b) for a, b in tr]
    for ph in ('RUNNING_PP', 'RUNNING_MPC'):
        m = st == ph
        e = np.abs(ey[m])
        o[ph] = dict(n=int(m.sum()), rms_ey=float(np.sqrt(np.mean(ey[m]**2))), med=float(np.median(e)),
                     p95=float(np.percentile(e, 95)), max=float(e.max()), rms_eh=float(np.sqrt(np.mean(eh[m]**2))),
                     max_eh=float(np.abs(eh[m]).max()), vx_mean=float(vx[m].mean()), vx_max=float(vx[m].max()))
    m = st == 'RUNNING_MPC'
    s = sol[m & ~np.isnan(sol)]
    o['solve'] = dict(mean=s.mean(), med=np.median(s), p95=np.percentile(s, 95), p99=np.percentile(s, 99), max=s.max(), n=len(s))
    # windowed MPC e_y RMS in 100 s windows after handover
    t0 = t[m][0]; w = []
    for k in range(7):
        mm = m & (t >= t0 + 100*k) & (t < t0 + 100*(k+1))
        if mm.sum() > 100: w.append(round(float(np.sqrt(np.mean(ey[mm]**2))), 3))
    o['mpc_ey_rms_100s'] = w
    big = np.where(m & (np.abs(ey) > 1.0))[0]
    o['first_ey_gt_1m_mpc'] = float(t[big[0]]) if len(big) else None
    o['frac_mpc_ey_gt_1m'] = float((np.abs(ey[m]) > 1.0).mean())
    # control smoothness MPC
    ok = (st[1:] == 'RUNNING_MPC') & (st[:-1] == 'RUNNING_MPC') & (np.diff(t) > 0)
    sd = np.array([float(r['steering_cmd_rad']) for r in c])
    dsd = (np.diff(sd) / np.where(np.diff(t) > 0, np.diff(t), 1))[ok]
    o['steer_rate_rms'] = float(np.sqrt(np.mean(dsd**2))); o['steer_rate_max'] = float(np.abs(dsd).max())
    o['steer_rms'] = float(np.sqrt(np.mean(sd[m]**2))); o['steer_abs_max'] = float(np.abs(sd[m]).max())
    o['dt_median'] = float(np.median(np.diff(t)))
    lt = rows(R + f'graphs/control/{arm}/lap_times.csv'); o['laps'] = [float(r['lap_time_s']) for r in lt]
    ho = rows(R + f'graphs/control/{arm}/handover_transient.csv')
    o['handover'] = dict(jump=max(abs(float(r['steering_jump_rad'])) for r in ho), v0=float(ho[0]['v_cmd_mps']), v1=float(ho[-1]['v_cmd_mps']), n=len(ho), dur=float(ho[-1]['t_since_switch_s']))
    gb = g.read(R + f'graphs/control/{arm}/raw/adaptive_stack.log')
    o['recuts'] = len(gb)
    mu = rows(R + f'graphs/identification/{arm}/raw/mu_commanded.csv')
    mt = np.array([float(r['t_s']) for r in mu if r['schedule'] != 'restore']); mv = np.array([float(r['commanded_tire_friction']) for r in mu if r['schedule'] != 'restore'])
    def plant(tt): return 0.70 * 9.81 * np.interp(tt, mt, mv)
    gid = [r for r in gb if not math.isnan(r['grip_ceiling_mps2'])]
    if gid:
        o['ceiling_over_plant'] = [round(min(r['grip_ceiling_mps2']/plant(r['t_run_s']) for r in gid), 3), round(max(r['grip_ceiling_mps2']/plant(r['t_run_s']) for r in gid), 3)]
        o['cap_over_plant_max'] = round(max(r['lateral_cap_mps2']/plant(r['t_run_s']) for r in gb), 3)
        o['refpeak_over_plant_max'] = round(max(r['reference_peak_mps2']/plant(r['t_run_s']) for r in gb), 3)
        rp = [(round(r['t_run_s'],1), r['reference_peak_mps2']/plant(r['t_run_s'])) for r in gb]
        o['refpeak_over_plant_argmax'] = max(rp, key=lambda x: x[1])
        o['util_range'] = [min(r['utilization'] for r in gid), max(r['utilization'] for r in gid)]
        o['shape_set'] = sorted({r['shape_utilization'] for r in gid}); o['axle_set'] = sorted({r['axle_ratio'] for r in gid})
        o['fastratio_range'] = [min(r['fast_mu_ratio'] for r in gid), max(r['fast_mu_ratio'] for r in gid)]
        o['pacejka_ceiling_values'] = sorted({r['pacejka_ceiling_mps2'] for r in gid}, reverse=True)
        o['lateral_cap_min'] = min(r['lateral_cap_mps2'] for r in gb); o['refpeak_first_last'] = [gb[0]['reference_peak_mps2'], gb[-1]['reference_peak_mps2']]
        o['sources'] = {s: sum(1 for r in gid if r['source'] == s) for s in {r['source'] for r in gid}}
        o['first_identified_recut_t'] = round(gid[0]['t_run_s'], 2)
        # plant at departure
    if o['first_ey_gt_1m_mpc']:
        o['plant_mu_at_departure'] = float(plant(o['first_ey_gt_1m_mpc'])/9.81)
    log = open(R + f'graphs/control/{arm}/raw/adaptive_stack.log', errors='replace').read()
    o['acm_accepted'] = log.count('accepted and stored new tire params'); o['acm_rejected'] = len(re.findall(r'sysid/update_params: .*rejected', log))
    o['mpc_updated'] = log.count('tire params updated via mpc/update_params'); o['mpc_rejected'] = log.count('mpc/update_params REJECTED')
    o['qp_fallbacks'] = log.count('fallback active'); o['vcrit_lines'] = re.findall(r'model check: C_front=(\d+) N/rad C_rear=(\d+) N/rad -> (\w+)[^\n]*?(?:v_crit=([\d.]+))?', log)[:12]
    col = rows(R + f'graphs/control/{arm}/raw/collisions.csv'); o['collisions'] = col[-1] if col else None
    # Ablation table: MPC samples before the first departure, rho_ref of Eq. (rho) held between re-cuts
    dep = o['first_ey_gt_1m_mpc']
    pre = m & (t < (dep if dep else t[-1] + 1))
    rt = np.array([r['t_run_s'] for r in gb]); rp = np.array([r['reference_peak_mps2'] for r in gb])
    k = np.searchsorted(rt, t, side='right') - 1
    rho = np.where(k >= 0, rp[np.maximum(k, 0)] / plant(t), np.nan)
    okp = pre[1:] & pre[:-1] & (np.diff(t) > 0)
    rate = (np.diff(sd) / np.where(np.diff(t) > 0, np.diff(t), 1))[okp]
    o['pre_departure'] = dict(
        rms_ey=float(np.sqrt(np.mean(ey[pre]**2))), max_rho=float(np.nanmax(rho[pre])),
        rho_over1_s=float(np.sum(rho[pre] > 1) * o['dt_median']),
        rho_at_departure=float(rho[np.searchsorted(t, dep)]) if dep else None,
        min_lateral_cap=min(r['lateral_cap_mps2'] for r in gb),
        steer_rate_rms=float(np.sqrt(np.mean(rate**2))), vx_mean=float(vx[pre].mean()),
        third_lap_end_s=float(t[li == 4][0]) if (li := np.array([int(r['lap_idx']) for r in c])).max() >= 4 else None)

print(json.dumps(out, indent=1, default=float))
