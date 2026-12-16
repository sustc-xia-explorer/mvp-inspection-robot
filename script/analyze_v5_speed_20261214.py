#!/usr/bin/env python3
"""V5 speed evidence: raw command v and applied_v minima/means, <0.10 s time.

Two definitions are reported for each run:
  A. original opening cross-section: vehicle rectangle intersects x=station.
  B. non-start/stop steady driving: same opening rows, excluding run start-up
     and final braking/stopping phases (and any standstill).
Start-up, final braking and within-opening deceleration/acceleration segments
are listed separately so means never hide a lower bound.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import yaml

BELOW = 0.0995  # 0.10 m/s cap with 0.5 mm/s numerical tolerance


def intervals(mask, times, min_gap=0.10):
    out, start, last = [], None, None
    for flag, t in zip(mask, times):
        if flag:
            if start is None:
                start = t
            last = t
        elif start is not None:
            out.append([start, last])
            start = last = None
    if start is not None:
        out.append([start, last])
    merged = []
    for a, b in out:
        if merged and a - merged[-1][1] <= min_gap:
            merged[-1][1] = b
        else:
            merged.append([a, b])
    return merged


def stats(rows, mask):
    idx = np.where(mask)[0]
    if len(idx) == 0:
        return dict(n=0, duration_s=0.0, min_raw=None, mean_raw=None,
                    min_applied=None, mean_applied=None,
                    below_raw_s=0.0, below_applied_s=0.0,
                    max_continuous_below_applied_s=0.0,
                    t0=None, t1=None)
    t = rows['t'][idx]
    raw = rows['raw'][idx]
    app = rows['applied'][idx]
    interval_t = intervals(app < BELOW, t, min_gap=0.05)
    max_below = max([b - a for a, b in interval_t], default=0.0)
    below_app = sum(b - a for a, b in interval_t)
    interval_r = intervals(raw < BELOW, t, min_gap=0.05)
    below_raw = sum(b - a for a, b in interval_r)
    return dict(
        n=int(len(idx)), duration_s=float(t[-1] - t[0]),
        min_raw=float(np.min(raw)), mean_raw=float(np.mean(raw)),
        min_applied=float(np.min(app)), mean_applied=float(np.mean(app)),
        below_raw_s=float(below_raw), below_applied_s=float(below_app),
        max_continuous_below_applied_s=float(max_below),
        t0=float(t[0]), t1=float(t[-1]))


def analyze_run(run_dir):
    scenario = yaml.safe_load((run_dir / 'scenario_snapshot.yaml').read_text())
    meta = scenario.get('test_metadata', {})
    station = float(meta.get('gap_station_x', 0.0))
    robot = meta.get('robot', {})
    length = float(robot.get('length', 0.495))
    width = float(robot.get('width', 0.36))
    summary = json.loads((run_dir / 'world/summary.json').read_text())
    verification = json.loads((run_dir / 'verification.json').read_text())
    metrics_path = run_dir / 'metrics.json'
    metrics = json.loads(metrics_path.read_text()) if metrics_path.is_file() else {}
    goal = summary['goals'][0]
    t0 = float(goal['wall_seconds'])
    rows = []
    with (run_dir / 'world/trajectory.csv').open() as stream:
        for row in csv.DictReader(stream):
            wall = float(row['wall_seconds'])
            if wall + 1e-9 < t0:
                continue
            rows.append(dict(
                t=wall - t0, x=float(row['x']), y=float(row['y']),
                yaw=float(row['yaw']), raw=float(row.get('raw_v') or 0.0),
                applied=float(row.get('applied_v') or 0.0)))
    if not rows:
        raise RuntimeError('no trajectory rows')
    data = dict(
        t=np.array([r['t'] for r in rows]),
        x=np.array([r['x'] for r in rows]),
        y=np.array([r['y'] for r in rows]),
        yaw=np.array([r['yaw'] for r in rows]),
        raw=np.array([r['raw'] for r in rows]),
        applied=np.array([r['applied'] for r in rows]))
    hx = (np.abs(np.cos(data['yaw'])) * length / 2.0 +
          np.abs(np.sin(data['yaw'])) * width / 2.0)
    opening = np.abs(data['x'] - station) <= hx + 1e-9
    opening_intervals = intervals(opening, data['t'])
    if not opening_intervals:
        raise RuntimeError('vehicle never crossed opening')
    open_start, open_end = opening_intervals[0][0], opening_intervals[-1][1]
    open_mask = (data['t'] >= open_start - 1e-9) & (data['t'] <= open_end + 1e-9)
    moving = data['applied'] > 0.01
    move_idx = np.where(moving)[0]
    if len(move_idx) == 0:
        raise RuntimeError('vehicle never moved')
    motion_start = float(data['t'][move_idx[0]])
    before_open = (data['t'] >= motion_start) & (data['t'] < open_start)
    peak_before = float(np.max(data['applied'][before_open])) if np.any(before_open) else float(np.max(data['applied']))
    startup_threshold = 0.9 * peak_before
    startup_end = motion_start
    for i in range(move_idx[0], len(data['t'])):
        if data['applied'][i] >= startup_threshold:
            startup_end = float(data['t'][i])
            break
    startup_mask = (data['t'] >= motion_start) & (data['t'] <= startup_end)
    last_moving = int(move_idx[-1])
    final_stop_start = float(data['t'][last_moving + 1]) if last_moving + 1 < len(data['t']) else float(data['t'][last_moving])
    final_stop_dur = float(data['t'][-1] - final_stop_start)
    after_open_start = open_end
    window = np.where((data['t'] >= after_open_start) & (data['t'] <= data['t'][last_moving]))[0]
    if len(window) == 0:
        window = np.arange(move_idx[0], last_moving + 1)
    peak_idx = int(window[np.argmax(data['applied'][window])])
    brake_start = float(data['t'][peak_idx])
    brake_mask = (data['t'] >= brake_start) & (data['t'] <= data['t'][last_moving])
    steady_mask = ((data['t'] >= startup_end) & (data['t'] < brake_start) &
                   moving)
    dv = np.gradient(data['applied'], data['t'])
    decel_mask = open_mask & (dv < -0.005)
    accel_mask = open_mask & (dv > 0.005)
    const_mask = open_mask & (np.abs(dv) <= 0.005)
    result = dict(
        name=run_dir.name, kind=meta.get('kind'), gap_m=meta.get('gap_m'),
        seed=meta.get('seed'),
        exit_side=(meta.get('exit_layout') or {}).get('side'),
        success=verification.get('success'),
        arrived=verification.get('arrived_signal'),
        arrival_time_s=metrics.get('arrival_time_s'),
        opening_t0=open_start, opening_t1=open_end,
        opening_s=stats(data, open_mask),
        steady_opening_s=stats(data, open_mask & steady_mask),
        steady_driving_s=stats(data, steady_mask),
        startup_s=stats(data, startup_mask),
        initial_standstill_s=motion_start,
        final_braking_s=stats(data, brake_mask),
        final_stop_s=final_stop_dur,
        opening_decel_s=stats(data, decel_mask),
        opening_accel_s=stats(data, accel_mask),
        opening_const_s=stats(data, const_mask))
    return result


def flatten(result):
    row = dict(name=result['name'], kind=result['kind'],
               gap_m=result['gap_m'], seed=result['seed'],
               exit_side=result['exit_side'],
               success=result['success'], arrived=result['arrived'],
               arrival_time_s=result['arrival_time_s'],
               opening_t0=result['opening_t0'],
               opening_t1=result['opening_t1'],
               initial_standstill_s=result['initial_standstill_s'],
               final_stop_s=result['final_stop_s'])
    for prefix, key in (('open', 'opening_s'),
                        ('steady_open', 'steady_opening_s'),
                        ('steady', 'steady_driving_s'),
                        ('startup', 'startup_s'),
                        ('brake', 'final_braking_s'),
                        ('open_decel', 'opening_decel_s'),
                        ('open_accel', 'opening_accel_s'),
                        ('open_const', 'opening_const_s')):
        item = result[key]
        for field in ('n', 'duration_s', 'min_raw', 'mean_raw',
                      'min_applied', 'mean_applied', 'below_raw_s',
                      'below_applied_s', 'max_continuous_below_applied_s'):
            row[prefix + '_' + field] = item[field]
    return row


def fmt(value, digits=4):
    if value is None:
        return 'N/A'
    if isinstance(value, float):
        return ('%.' + str(digits) + 'f') % value
    return str(value)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    results = []
    runs = args.batch / 'runs'
    for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
        if not (run_dir / 'verification.json').is_file():
            continue
        try:
            results.append(analyze_run(run_dir))
        except Exception as exc:
            results.append(dict(name=run_dir.name,
                                error='%s: %s' % (type(exc).__name__, exc)))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.with_suffix('.json').write_text(
        json.dumps(results, indent=2, ensure_ascii=False) + '\n')
    flat = [flatten(r) for r in results if 'error' not in r]
    if flat:
        keys = list(flat[0].keys())
        with args.output.with_suffix('.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=keys)
            writer.writeheader()
            writer.writerows(flat)
    lines = ['# V5 过口/稳态速度原始统计（<0.10 判定阈值 %.4f m/s）' % BELOW, '',
             '| case | gap | exit | 成功 | 到达 | 开口区间 s | 开口 raw min/mean | 开口 applied min/mean | 开口 applied<0.10 时长 s | 稳态开口 applied min/mean | 稳态开口 <0.10 s | 起步 min/mean | 制动 min/mean | 开口减速段 applied min/mean/dur | 开口加速段 applied min/mean/dur |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for row in flat:
        lines.append('| %s | %s | %s | %s | %s | %.2f–%.2f | %s/%s | %s/%s | %s | %s/%s | %s | %s/%s | %s/%s | %s/%s/%.2f | %s/%s/%.2f |' % (
            row['name'], row['gap_m'], row['exit_side'], row['success'],
            fmt(row['arrival_time_s'], 1), row['opening_t0'], row['opening_t1'],
            fmt(row['open_min_raw']), fmt(row['open_mean_raw']),
            fmt(row['open_min_applied']), fmt(row['open_mean_applied']),
            fmt(row['open_below_applied_s'], 2),
            fmt(row['steady_open_min_applied']),
            fmt(row['steady_open_mean_applied']),
            fmt(row['steady_open_below_applied_s'], 2),
            fmt(row['startup_min_applied']), fmt(row['startup_mean_applied']),
            fmt(row['brake_min_applied']), fmt(row['brake_mean_applied']),
            fmt(row['open_decel_min_applied']),
            fmt(row['open_decel_mean_applied']),
            row['open_decel_duration_s'],
            fmt(row['open_accel_min_applied']),
            fmt(row['open_accel_mean_applied']),
            row['open_accel_duration_s']))
    args.output.with_suffix('.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', args.output, 'runs', len(flat))


if __name__ == '__main__':
    main()
