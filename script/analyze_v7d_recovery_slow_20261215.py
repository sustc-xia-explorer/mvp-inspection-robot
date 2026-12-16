#!/usr/bin/env python3
"""Classify every V7D recovery event with recovery_s > 2.0 s using trajectory
and dense global path: standing still, slow restart, gradual heading
straightening while moving, or reoccupied. Reports speed range, longest stop,
displacement, heading error change and replay link."""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import yaml

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402


def interp_row(rows, t):
    if not rows:
        return None
    if t <= rows[0]['t']:
        return rows[0]
    if t >= rows[-1]['t']:
        return rows[-1]
    lo, hi = 0, len(rows) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if rows[mid]['t'] <= t:
            lo = mid
        else:
            hi = mid
    a, b = rows[lo], rows[hi]
    u = (t - a['t']) / max(b['t'] - a['t'], 1e-9)
    out = {}
    for k in ('x', 'y', 'yaw', 'v', 'raw_v'):
        if k in a:
            out[k] = a[k] + u * (b[k] - a[k])
    out['t'] = t
    return out


def win_metrics(rows, dense, a, b):
    rr = [r for r in rows if a - 1e-9 <= r['t'] <= b + 1e-9]
    if not rr:
        return None
    ts = [r['t'] for r in rr]
    vs = [r['v'] for r in rr]
    min_v = min(vs); max_v = max(vs)
    stop_s = 0.0
    start = None
    for i, r in enumerate(rr):
        if abs(r['v']) < 0.01:
            if start is None:
                start = r['t']
        else:
            if start is not None:
                stop_s += r['t'] - start
                start = None
    if start is not None:
        stop_s += rr[-1]['t'] - start
    ahead = rr[0]
    disp = 0.0
    for x, y in zip(rr, rr[1:]):
        disp += math.hypot(y['x'] - x['x'], y['y'] - x['y'])
    straight = math.hypot(rr[-1]['x'] - rr[0]['x'], rr[-1]['y'] - rr[0]['y'])
    hers = []
    cross = 0.0
    for r in rr:
        _, s, proj = idm.path_project(dense, r['x'], r['y'])
        tangent = idm.path_tangent(dense, s)
        hers.append(abs(math.degrees(idm.WRAP(r['yaw'] - tangent))))
        cross = max(cross, math.hypot(r['x'] - proj[0], r['y'] - proj[1]))
    slow_s = 0.0
    for x, y in zip(rr, rr[1:]):
        if abs(x['v']) >= 0.01 and max(abs(x['v']), abs(y['v'])) < 0.10:
            slow_s += y['t'] - x['t']
    return dict(n=len(rr), duration_s=round(rr[-1]['t'] - rr[0]['t'], 3),
                min_v=round(min_v, 4), max_v=round(max_v, 4),
                stop_s=round(stop_s, 3), slow_moving_0_01_0_10_s=round(slow_s, 3),
                displacement_m=round(disp, 4),
                straightline_m=round(straight, 4),
                yaw_start_rad=round(rr[0].get('yaw', 0.0), 4),
                yaw_end_rad=round(rr[-1].get('yaw', 0.0), 4),
                yaw_change_deg=round(math.degrees(idm.WRAP(rr[-1].get('yaw', 0.0) - rr[0].get('yaw', 0.0))), 2),
                heading_error_start_deg=round(hers[0], 2),
                heading_error_min_deg=round(min(hers), 2),
                heading_error_max_deg=round(max(hers), 2),
                heading_error_end_deg=round(hers[-1], 2),
                max_cross_track_m=round(cross, 4))


def classify(event, after, whole, next_event):
    reasons = []
    if after is None:
        return 'unrecovered_or_no_rows', ['no_rows']
    if after['stop_s'] >= 0.4 or (after['duration_s'] >= 0.5 and after['stop_s'] / after['duration_s'] > 0.5):
        reasons.append('standing_still_after_clear')
    if after['slow_moving_0_01_0_10_s'] >= 0.4 and after['max_v'] < 0.12:
        reasons.append('slow_restart')
    if (not event.get('had_stop') and after['displacement_m'] > 0.05 and
            after['heading_error_start_deg'] > 10.0 and
            after['heading_error_end_deg'] <= 10.01):
        reasons.append('gradual_heading_straightening_while_moving')
    if next_event is not None and next_event.get('start', 1e9) <= event.get('end', 0) + (event.get('recovery_s') or 0) + 0.05:
        reasons.append('reoccupied_again')
    if not reasons:
        if event.get('had_stop') and after['max_v'] < 0.12:
            reasons.append('slow_restart')
        elif after['heading_error_start_deg'] > 10.0:
            reasons.append('heading_realignment_while_moving')
        else:
            reasons.append('slow_progress_other')
    return '+'.join(reasons), reasons


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root', type=Path, default=Path('results_20261215'))
    ap.add_argument('--output', type=Path,
                    default=Path('results_20261215/v7d_recovery_slow'))
    ap.add_argument('--threshold', type=float, default=2.0)
    args = ap.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    results = []
    for batch in ('v7d_block', 'v7d_rest'):
        runs = args.root / batch / 'runs'
        if not runs.is_dir():
            continue
        for rd in sorted(p for p in runs.iterdir() if p.is_dir()):
            if not (rd / 'verification.json').is_file():
                continue
            mp = rd / 'metrics.json'
            if not mp.is_file():
                continue
            m = json.loads(mp.read_text())
            events = m.get('recovery_events') or []
            slow = [e for e in events if e.get('recovery_s') is not None and
                    e['recovery_s'] > args.threshold]
            if not slow:
                continue
            world = rd / 'world'
            summ = json.loads((world / 'summary.json').read_text())
            goal = summ['goals'][0]
            t0 = float(goal['wall_seconds'])
            rows = idm.load_trajectory(world / 'trajectory.csv', t0)
            path_points = json.loads((world / 'goal_001_path.json').read_text())
            dense = idm.densify(path_points)
            for idx, e in enumerate(events):
                if e.get('recovery_s') is None or e['recovery_s'] <= args.threshold:
                    continue
                a, b = float(e['start']), float(e['end'])
                rec_end = b + float(e['recovery_s'])
                after = win_metrics(rows, dense, b, rec_end)
                whole = win_metrics(rows, dense, a, rec_end)
                nxt = events[idx + 1] if idx + 1 < len(events) else None
                cls, reasons = classify(e, after, whole, nxt)
                results.append(dict(
                    name=rd.name, batch=batch, path=str(rd),
                    replay='/'.join(['replays', rd.name, 'replay.html']),
                    event_index=idx, start_s=round(a, 3), end_s=round(b, 3),
                    recovery_s=round(float(e['recovery_s']), 3),
                    names=';'.join(e.get('names') or []),
                    had_stop=e.get('had_stop'), stop_duration_s=e.get('stop_duration'),
                    recovered=e.get('recovered'), open_at_end=e.get('open_at_end'),
                    heading_error_at_recovery_deg=e.get('heading_error_deg'),
                    classification=cls, reasons=';'.join(reasons),
                    after_clear=after, whole_event=whole,
                    next_event_start=(None if nxt is None else round(float(nxt['start']), 3))))
    (out / 'v7d_recovery_slow.json').write_text(
        json.dumps(results, indent=2, ensure_ascii=False) + '\n')
    if results:
        keys = ['name', 'batch', 'start_s', 'end_s', 'recovery_s', 'names',
                'had_stop', 'stop_duration_s', 'heading_error_at_recovery_deg',
                'classification', 'reasons', 'replay']
        with (out / 'v7d_recovery_slow.csv').open('w', newline='') as f:
            w = csv.writer(f); w.writerow(keys)
            for r in results:
                w.writerow([r.get(k) for k in keys])
    lines = ['# V7D 恢复时间 > %.1f s 事件逐例分类与轨迹证据' % args.threshold, '',
             '定义：recovery_s=真值路径占用区间结束(end)到首个 applied_v>=0.05 且航向误差<=10°的时刻；'
             'after_clear 统计 [end, end+recovery_s]，whole 统计 [start, end+recovery_s]；'
             '位移为轨迹累计位移，航向误差相对 world/goal_001_path.json 稠密路径切向。', '',
             '| case | event idx | names | start–end s | recovery s | had_stop/最长停 s | 分类 | 恢复段 v min–max | 恢复段停 s/缓行 s | 位移 m | 航向误差 start→min→max→end ° | 最大横偏 m | 占用前段 v min–max | 再次占用? | 回放 |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in results:
        w = r['whole_event'] or {}
        a = r['after_clear'] or {}
        lines.append('| %s | %d | %s | %.2f–%.2f | %.2f | %s/%.2f | %s | %.4f–%.4f | %.2f/%.2f | %.3f | %.2f→%.2f→%.2f→%.2f | %.3f | %.4f–%.4f | %s | %s |' % (
            r['name'], r['event_index'], r['names'], r['start_s'], r['end_s'],
            r['recovery_s'], r['had_stop'], r['stop_duration_s'] or 0,
            r['classification'], a.get('min_v', 0), a.get('max_v', 0),
            a.get('stop_s', 0), a.get('slow_moving_0_01_0_10_s', 0),
            a.get('displacement_m', 0), a.get('heading_error_start_deg', 0),
            a.get('heading_error_min_deg', 0), a.get('heading_error_max_deg', 0),
            a.get('heading_error_end_deg', 0), a.get('max_cross_track_m', 0),
            w.get('min_v', 0), w.get('max_v', 0),
            '是' if 'reoccupied_again' in r['reasons'] else '否', r['replay']))
    lines += ['', '注：仅列出 recovery_s > %.1f s 的实际事件；完整事件表在 JSON/CSV；回放路径相对离线演示根目录。' % args.threshold]
    (out / 'v7d_recovery_slow.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', out, 'slow_events', len(results))


if __name__ == '__main__':
    main()
