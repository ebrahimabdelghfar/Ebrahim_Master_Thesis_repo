"""Grip budget of the MPC reference over a run, recovered from adaptive_stack.log.

mpc_node logs one `loaded ... raceline waypoints` line each time it re-cuts the
reference, carrying every term of the budget. Timestamps are placed on
controller.csv's `t_run_s` through the controller benchmark's periodic
`[t= ...s]` lines, which carry both clocks at once.
"""

import math
import re
import statistics

_STAMP = r'\[(\d+\.\d+)\]'
_TICK = re.compile(_STAMP + r' \[adaptive_controller_benchmark_node\]: \[t=\s*([\d.]+)s\]')
_LOADED = re.compile(
    _STAMP + r' \[mpc_path_tracking\]: loaded \d+ raceline waypoints at speed cap ([\d.]+) m/s, '
    r'lateral cap ([\d.]+) m/s\^2 \([\d.]+ g, (.*)\); reference now peaks at ([\d.]+) m/s\^2')
_GRIP = re.compile(
    r'grip ceiling ([\d.]+) m/s\^2 \(Pacejka D ([\d.]+) x fast mu ratio ([\d.]+), ([^)]+)\) '
    r'x ([\d.inf]+) utilization \(base ([\d.]+), shape ([\d.]+)\) x ([\d.]+) binding axle '
    r'under braking = ([\d.inf]+)')

COLUMNS = ('t_run_s', 'speed_cap_mps', 'lateral_cap_mps2', 'grip_ceiling_mps2',
           'pacejka_ceiling_mps2', 'fast_mu_ratio', 'utilization', 'shape_utilization',
           'axle_ratio', 'lateral_grip_mps2', 'reference_peak_mps2', 'source')


def clock_offset(lines):
    """Log stamp minus `t_run_s`, as the median over the benchmark's tick lines."""
    offsets = [float(m.group(1)) - float(m.group(2))
               for m in map(_TICK.search, lines) if m]
    return statistics.median(offsets) if offsets else None


def parse(lines):
    """One dict per reference re-cut, keyed by COLUMNS; [] when the log has no tick lines."""
    lines = list(lines)
    offset = clock_offset(lines)
    if offset is None:
        return []
    rows = []
    for m in map(_LOADED.search, lines):
        if not m:
            continue
        row = dict.fromkeys(COLUMNS, math.nan)
        row['t_run_s'] = float(m.group(1)) - offset
        row['speed_cap_mps'] = float(m.group(2))
        row['lateral_cap_mps2'] = float(m.group(3))
        row['reference_peak_mps2'] = float(m.group(5))
        grip = _GRIP.search(m.group(4))
        if grip:
            (row['grip_ceiling_mps2'], row['pacejka_ceiling_mps2'], row['fast_mu_ratio'],
             row['utilization'], row['shape_utilization'], row['axle_ratio'],
             row['lateral_grip_mps2']) = (float(grip.group(i)) for i in (1, 2, 3, 5, 7, 8, 9))
            row['source'] = grip.group(4)
        else:
            row['source'] = m.group(4)
        rows.append(row)
    return rows


def read(path):
    with open(path, errors='replace') as f:
        return parse(f)
