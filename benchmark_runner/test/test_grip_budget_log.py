"""Parsing the MPC's reference re-cut lines out of adaptive_stack.log."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import grip_budget_log  # noqa: E402
from compare_scenarios import _mpc_smoothness  # noqa: E402

TICKS = [
    '[adaptive_controller_benchmark_node-4] [INFO] [1000.500000000] '
    '[adaptive_controller_benchmark_node]: [t=   4.2s] N=200 RMS(e_y)=2.6281m',
    '[adaptive_controller_benchmark_node-4] [INFO] [1004.500000000] '
    '[adaptive_controller_benchmark_node]: [t=   8.2s] N=400 RMS(e_y)=2.0574m',
]
COLD = ('[mpc_node-2] [INFO] [996.300000000] [mpc_path_tracking]: loaded 2916 raceline '
        'waypoints at speed cap 27.77 m/s, lateral cap 6.50 m/s^2 (0.66 g, '
        'limits.lateral_accel_max, no tire identification yet); reference now peaks at '
        '4.98 m/s^2 (0.51 g)')
IDENTIFIED = (
    '[mpc_node-2] [INFO] [1086.300000000] [mpc_path_tracking]: loaded 2916 raceline waypoints '
    'at speed cap 27.77 m/s, lateral cap 5.69 m/s^2 (0.58 g, grip ceiling 9.87 m/s^2 '
    '(Pacejka D 9.87 x fast mu ratio 1.00, fast mu live) x 0.69 utilization (base 0.75, '
    'shape 0.75) x 0.84 binding axle under braking = 5.69, capped by '
    'limits.lateral_accel_max 6.50); reference now peaks at 4.98 m/s^2 (0.51 g)')


def test_recuts_are_placed_on_the_run_clock():
    rows = grip_budget_log.parse(TICKS + [COLD, IDENTIFIED])
    assert len(rows) == 2
    assert math.isclose(rows[0]['t_run_s'], 0.0, abs_tol=1e-6)
    assert math.isnan(rows[0]['grip_ceiling_mps2'])
    identified = rows[1]
    assert math.isclose(identified['t_run_s'], 90.0, abs_tol=1e-6)
    assert identified['grip_ceiling_mps2'] == 9.87
    assert identified['utilization'] == 0.69
    assert identified['axle_ratio'] == 0.84
    assert identified['lateral_grip_mps2'] == 5.69
    assert identified['source'] == 'fast mu live'


def test_a_log_without_ticks_has_no_clock():
    assert grip_budget_log.parse([COLD, IDENTIFIED]) == []


def test_smoothness_counts_only_consecutive_mpc_samples():
    def row(t, state, steer, speed):
        return {'t_run_s': t, 'state': state, 'steering_cmd_rad': steer, 'speed_cmd_mps': speed}
    rows = [row(0.0, 'SWITCHING_TO_MPC', 0.5, 10.0), row(0.1, 'RUNNING_MPC', 0.0, 10.0),
            row(0.2, 'RUNNING_MPC', 0.01, 10.5), row(0.3, 'RUNNING_MPC', 0.01, 10.5)]
    out = _mpc_smoothness(rows)
    assert math.isclose(out['steer_rate_max'], 0.1)
    assert math.isclose(out['speed_cmd_rate_max'], 5.0)
