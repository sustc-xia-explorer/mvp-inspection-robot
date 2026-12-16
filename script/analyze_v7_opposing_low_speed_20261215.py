#!/usr/bin/env python3
"""V7 opposing supplemental: strict main-interval metrics plus every <0.10
applied/raw sample and diagnostic reasons, classified start/main/end."""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402

THRESH = 0.10


def intervals(t, mask, min_gap=0.10, min_len=0.0):
    raw = []
    a = b = None
    for i, on in enumerate(mask):
        if not on:
            continue
        if a is None:
            a = b = i
        elif t[i] - t[b] <= min_gap:
            b = i
        else:
            if t[b] - t[a] >= min_len:
                raw.append((float(t[a]), float(t[b]), int(b - a + 1)))
            a = b = i
    if a is not None and t[b] - t[a] >= min_len:
        raw.append((float(t[a]), float(t[b]), int(b - a + 1)))
    return raw


def counts(ds, key):
    out = {}
    for d in ds:
        v = str(d.get(key, '') or '')
        if v and v not in ('clear', '-', 'missing'):
            out[v] = out.get(v, 0) + 1
    return out


def analyze(run):
    metrics = json.loads((run / 'metrics.json').read_text())
    verification = json.loads((run / 'verification.json').read_text())
    summ = json.loads((run / 'world/summary.json').read_text())
    t0g = float(summ['goals'][0]['wall_seconds'])
    rows = idm.load_trajectory(run / 'world/trajectory.csv', t0g)
    t = np.array([r['t'] for r in rows])
    app = np.array([r['v'] for r in rows])
    raw = np.array([r['raw_v'] for r in rows])
    arrival = metrics.get('arrival_time_s')
    before = [i for i, r in enumerate(rows) if arrival is None or r['t'] <= arrival + 1e-6]
    above = [i for i in before if app[i] >= THRESH - 1e-9]
    i0, i1 = above[0], above[-1]
    main = np.zeros(len(rows), bool)
    main[i0:i1 + 1] = True
    start_mask = np.zeros(len(rows), bool); start_mask[:i0 + 1] = True
    end_mask = np.zeros(len(rows), bool); end_mask[i1:] = True
    diags = json.loads((run / 'diagnostics.json').read_text())
    if rows[0].get('stamp') is not None:
        off = rows[0]['stamp'] / 1e9 - rows[0]['t']
        dts = [float(d.get('time', 0)) - off for d in diags]
    else:
        dts = [float(d.get('time', 0)) for d in diags]
    pairs = sorted(zip(dts, diags), key=lambda x: x[0])

    def diag_range(a, b):
        return [d for dt, d in pairs if a - 0.15 <= dt <= b + 0.15]

    def reason_block(a, b):
        ds = diag_range(a, b)
        out = dict(frames=len(ds),
                   motion_phase=counts(ds, 'motion_phase'),
                   avoidance_state=counts(ds, 'avoidance_state'),
                   strategy=counts(ds, 'local_avoidance_strategy'),
                   stop_reason=counts(ds, 'stop_reason'),
                   local_reason=counts(ds, 'local_avoidance_reason'),
                   observing=sum(str(d.get('observing_crossing', '')).lower() == 'true' for d in ds),
                   passing_stopped=sum(str(d.get('passing_stopped', '')).lower() == 'true' for d in ds),
                   oncoming_separated=sum(str(d.get('oncoming_separated', '')).lower() == 'true' for d in ds),
                   blocked=sum(str(d.get('local_avoidance_blocked', '')).lower() == 'true' for d in ds),
                   crossing_conflict=sum(str(d.get('crossing_conflict', '')).lower() == 'true' for d in ds),
                   solved_false=sum(str(d.get('solved', '')).lower() == 'false' for d in ds))
        return out

    def events(mask, tag):
        out = []
        for a, b, nrow in intervals(t, mask):
            m = (t >= a - 1e-9) & (t <= b + 1e-9)
            out.append(dict(segment=tag, start=round(a, 3), end=round(b, 3),
                            duration_s=round(b - a, 3), samples=int(nrow),
                            applied_min=round(float(np.min(app[m])), 4),
                            raw_min=round(float(np.min(raw[m])), 4),
                            reasons=reason_block(a, b)))
        return out

    all_app_low = []
    for tag, mask in (('start', start_mask & (app < THRESH - 1e-9)),
                      ('main', main & (app < THRESH - 1e-9)),
                      ('end', end_mask & (app < THRESH - 1e-9))):
        all_app_low += events(mask, tag)
    main_raw_low = events(main & (raw < THRESH - 1e-9), 'main_raw')
    return dict(
        name=metrics.get('name'), profile=metrics.get('profile'),
        arrival_time_s=arrival,
        min_clearance_m=metrics.get('min_clearance_m'),
        collision=bool(verification.get('world', {}).get('collision_count', 0)),
        collision_count=verification.get('world', {}).get('collision_count', 0),
        main_start_s=round(float(t[i0]), 3), main_end_s=round(float(t[i1]), 3),
        main_applied_min=round(float(np.min(app[main])), 4),
        main_raw_min=round(float(np.min(raw[main])), 4),
        main_below_0_10_applied_samples=int(np.sum(main & (app < THRESH - 1e-9))),
        main_below_0_10_raw_samples=int(np.sum(main & (raw < THRESH - 1e-9))),
        start_segment_min_applied=round(float(np.min(app[start_mask])), 4),
        end_segment_min_applied=round(float(np.min(app[end_mask])), 4),
        start_below_samples=int(np.sum(start_mask & (app < THRESH - 1e-9))),
        end_below_samples=int(np.sum(end_mask & (app < THRESH - 1e-9))),
        applied_low_speed_events=all_app_low,
        main_raw_low_speed_events=main_raw_low,
        qp_failures=metrics.get('qp_failures'),
        planner_p99_ms=metrics.get('planner_p99_ms'),
        planner_max_ms=metrics.get('planner_max_ms'),
        deadline_misses_100ms=metrics.get('deadline_misses_100ms'),
        stop_count=metrics.get('stop_count'),
        stop_intervals=metrics.get('stop_intervals'),
        stopped_total_s=metrics.get('stopped_total_s'),
        unmotivated_max_s=metrics.get('unmotivated_max_s'))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--batch', type=Path, required=True)
    ap.add_argument('--names', required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    names = [x.strip() for x in args.names.split(',') if x.strip()]
    out_rows = []
    for n in names:
        out_rows.append(analyze(args.batch / 'runs' / n))
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'v7_opposing_low_speed.json').write_text(
        json.dumps(out_rows, indent=2, ensure_ascii=False) + '\n')
    lines = ['# V7 对向探针低速样本与原因补充（严格 V6 主区间标准）', '',
             '| case | 主区间 applied min | 主区间 raw min | 主区间<0.10 applied 样本 | 主区间<0.10 raw 样本 | 起点段 applied min/样本 | 终点段 applied min/样本 | 到达 s | 最小净距 m | 碰撞数 | 全程停车次(含起终点)/总s | QP | P99/max ms | 失败/说明 |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in out_rows:
        note = '; '.join(filter(None, [
            'main applied<0.10' if r['main_below_0_10_applied_samples'] > 0 else 'main applied>=0.10',
            'main raw<0.10' if r['main_below_0_10_raw_samples'] > 0 else '']))
        lines.append('| %s | %.4f | %.4f | %d | %d | %.4f/%d | %.4f/%d | %.1f | %.4f | %s | %s/%s | %s | %s/%s | %s |' % (
            r['name'], r['main_applied_min'], r['main_raw_min'],
            r['main_below_0_10_applied_samples'],
            r['main_below_0_10_raw_samples'],
            r['start_segment_min_applied'], r['start_below_samples'],
            r['end_segment_min_applied'], r['end_below_samples'],
            r['arrival_time_s'], r['min_clearance_m'],
            r['collision_count'], r['stop_count'], r['stopped_total_s'],
            r['qp_failures'], r['planner_p99_ms'], r['planner_max_ms'], note))
    lines += ['', '## 全部 applied<0.10 事件（含起终点，逐条原因）', '']
    for r in out_rows:
        lines.append('### %s' % r['name'])
        if not r['applied_low_speed_events']:
            lines.append('- 无 applied<0.10 样本。')
        for e in r['applied_low_speed_events']:
            rs = e['reasons']
            lines.append('- [%s] %.2f–%.2f s (%.2f s, %d 点) applied min %.4f, raw min %.4f；%s' % (
                e['segment'], e['start'], e['end'], e['duration_s'],
                e['samples'], e['applied_min'], e['raw_min'],
                json.dumps(rs, ensure_ascii=False)))
        lines.append('')
        lines.append('### %s main raw<0.10 事件（applied 仍>=0.10，仅警告）' % r['name'])
        if not r['main_raw_low_speed_events']:
            lines.append('- 无 main raw<0.10 样本。')
        for e in r['main_raw_low_speed_events']:
            lines.append('- [main_raw] %.2f–%.2f s (%.2f s, %d 点) applied min %.4f, raw min %.4f；%s' % (
                e['start'], e['end'], e['duration_s'], e['samples'],
                e['applied_min'], e['raw_min'],
                json.dumps(e['reasons'], ensure_ascii=False)))
        lines.append('')
    (args.output / 'v7_opposing_low_speed.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', args.output, 'rows', len(out_rows))


if __name__ == '__main__':
    main()
