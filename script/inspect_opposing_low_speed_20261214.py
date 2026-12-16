#!/usr/bin/env python3
"""Inspect low-speed (<0.10 m/s) main-interval events to separate waiting from transient tracking/replan."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402

THRESH = 0.10


def intervals(t, mask, min_gap=0.10, min_len=0.05):
    out = []
    start = None
    last = None
    for i, on in enumerate(mask):
        if not on:
            continue
        if start is None:
            start = last = i
        elif t[i] - t[last] <= min_gap:
            last = i
        else:
            if t[last] - t[start] >= min_len:
                out.append((float(t[start]), float(t[last])))
            start = last = i
    if start is not None and t[last] - t[start] >= min_len:
        out.append((float(t[start]), float(t[last])))
    return out


def inspect(run_dir):
    metrics = json.loads((run_dir / 'metrics.json').read_text())
    summary = json.loads((run_dir / 'world/summary.json').read_text())
    t0 = float(summary['goals'][0]['wall_seconds'])
    rows = idm.load_trajectory(run_dir / 'world/trajectory.csv', t0)
    t = np.array([r['t'] for r in rows])
    app = np.array([r['v'] for r in rows])
    raw = np.array([r['raw_v'] for r in rows])
    arrival = metrics.get('arrival_time_s')
    before = [i for i, r in enumerate(rows) if arrival is None or r['t'] <= arrival + 1e-6]
    above = [i for i in before if app[i] >= THRESH - 1e-9]
    if not above:
        return dict(name=metrics.get('name'), events=[])
    i0, i1 = above[0], above[-1]
    main_mask = np.zeros(len(rows), bool)
    main_mask[i0:i1 + 1] = True
    low_mask = main_mask & (app < THRESH - 1e-9)
    events = []
    diags = json.loads((run_dir / 'diagnostics.json').read_text())
    if rows[0].get('stamp') is not None:
        offset = rows[0]['stamp'] / 1e9 - rows[0]['t']
        dts = [float(d.get('time', 0.0)) - offset for d in diags]
    else:
        dts = [float(d.get('time', 0.0)) for d in diags]
    pairs = sorted(zip(dts, diags), key=lambda x: x[0])

    def present(d, key):
        return str(d.get(key, '')).lower() == 'true'

    def counts(ds, key):
        out = {}
        for d in ds:
            v = str(d.get(key, '') or '')
            if v:
                out[v] = out.get(v, 0) + 1
        return out

    for a, b in intervals(t, low_mask):
        mask = (t >= a - 1e-9) & (t <= b + 1e-9)
        ds = [d for dt, d in pairs if a - 0.15 <= dt <= b + 0.15]
        idx = np.where(mask)[0]
        # trajectory columns available in loader rows
        min_i = int(idx[np.argmin(app[idx])])
        row = rows[min_i]

        def num(d, k):
            try:
                return float(d.get(k, ''))
            except (TypeError, ValueError):
                return None

        ar = [num(d, 'approach_reference') for d in ds if num(d, 'approach_reference') is not None]
        cmd = [num(d, 'cmd_v') for d in ds if num(d, 'cmd_v') is not None]
        raw_a = [num(d, 'raw_v') for d in ds if num(d, 'raw_v') is not None]
        control = [num(d, 'control_speed') for d in ds if num(d, 'control_speed') is not None]
        md = [num(d, 'min_distance') for d in ds if num(d, 'min_distance') is not None]
        ps = [num(d, 'passage_reference_mps') for d in ds if num(d, 'passage_reference_mps') is not None]
        he = [num(d, 'heading_error') for d in ds if num(d, 'heading_error') is not None]
        lrhe = [num(d, 'local_route_heading_error') for d in ds if num(d, 'local_route_heading_error') is not None]
        lra = [num(d, 'local_avoidance_replans') for d in ds if num(d, 'local_avoidance_replans') is not None]
        events.append(dict(
            start=round(a, 3), end=round(b, 3), duration_s=round(b - a, 3),
            applied_min=round(float(np.min(app[idx])), 4),
            raw_min=round(float(np.min(raw[idx])), 4),
            at_min_t=round(float(t[min_i]), 3),
            at_min_row={k: row.get(k) for k in
                        ('v', 'raw_v', 'cmd_v', 'cmd_w', 'x', 'y', 'yaw') if k in row},
            blocked_frames=sum(present(d, 'local_avoidance_blocked') for d in ds),
            crossing_conflict_frames=sum(present(d, 'crossing_conflict') for d in ds),
            solved_false=sum(str(d.get('solved', '')).lower() == 'false' for d in ds),
            motion_phase=counts(ds, 'motion_phase'),
            avoidance_state=counts(ds, 'avoidance_state'),
            strategy=counts(ds, 'local_avoidance_strategy'),
            local_reason=counts(ds, 'local_avoidance_reason'),
            stop_reason=counts(ds, 'stop_reason'),
            approach_reference_range=[min(ar), max(ar)] if ar else None,
            cmd_v_range=[min(cmd), max(cmd)] if cmd else None,
            raw_v_range=[min(raw_a), max(raw_a)] if raw_a else None,
            control_speed_range=[min(control), max(control)] if control else None,
            passage_reference_range=[min(ps), max(ps)] if ps else None,
            heading_error_range=[min(he), max(he)] if he else None,
            local_route_heading_error_range=[min(lrhe), max(lrhe)] if lrhe else None,
            local_avoidance_active_frames=sum(present(d, 'local_avoidance_active') for d in ds),
            local_replans_range=[min(lra), max(lra)] if lra else None,
            proximity_stop_frames=sum(present(d, 'proximity_stop') for d in ds),
            min_distance_range=[min(md), max(md)] if md else None,
            diag_frames=len(ds)))
    return dict(name=metrics.get('name'), min_applied=round(float(np.min(app[main_mask])), 4),
                min_raw=round(float(np.min(raw[main_mask])), 4), events=events)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('runs', nargs='+', type=Path)
    args = ap.parse_args()
    for run in args.runs:
        print(json.dumps(inspect(run), ensure_ascii=False))


if __name__ == '__main__':
    main()
